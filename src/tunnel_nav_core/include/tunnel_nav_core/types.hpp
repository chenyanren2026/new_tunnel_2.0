// Copyright 2026 tunnel_nav authors. Apache-2.0.
// Basic geometry / data types shared by every tunnel_nav module.
#pragma once  // 防止同一编译单元重复包含此头文件

#include <algorithm>  // 引入algorithm的声明
#include <cmath>  // 引入cmath的声明
#include <cstdint>  // 引入cstdint的声明
#include <limits>  // 引入limits的声明
#include <string>  // 引入string的声明
#include <vector>  // 引入vector的声明

namespace tnav {  // 限定符号作用域

constexpr double kPi = 3.14159265358979323846;  // 角度与标量运算，设置kPi
constexpr double kInf = std::numeric_limits<double>::infinity();  // 角度与标量运算，设置kInf

inline double clamp(double v, double lo, double hi) { return std::max(lo, std::min(hi, v)); }  // 直接返回std::max(lo, std::min(hi, v))
inline double wrapToPi(double a) {  // 声明接口，用于角度与标量运算
  while (a > kPi) a -= 2.0 * kPi;  // 角度与标量运算，条件成立时继续迭代
  while (a < -kPi) a += 2.0 * kPi;  // 角度与标量运算，条件成立时继续迭代
  return a;  // 角度与标量运算，返回a
}  // 结束wrapToPi函数
inline double sqr(double v) { return v * v; }  // 直接返回v * v

// ----------------------------------------------------------------------------- Vec2
struct Vec2 {  // 定义Vec2，用于二维向量运算
  double x{0.0};  // 声明x，用于二维向量运算
  double y{0.0};  // 声明y，用于二维向量运算

  Vec2() = default;  // 调用Vec2完成二维向量运算中的当前步骤
  Vec2(double x_, double y_) : x(x_), y(y_) {}  // 调用Vec2完成二维向量运算中的当前步骤

  Vec2 operator+(const Vec2& o) const { return {x + o.x, y + o.y}; }  // 补充二维向量运算所需的参数或表达式
  Vec2 operator-(const Vec2& o) const { return {x - o.x, y - o.y}; }  // 补充二维向量运算所需的参数或表达式
  Vec2 operator*(double s) const { return {x * s, y * s}; }  // 补充二维向量运算所需的参数或表达式
  Vec2 operator/(double s) const { return {x / s, y / s}; }  // 补充二维向量运算所需的参数或表达式
  Vec2& operator+=(const Vec2& o) { x += o.x; y += o.y; return *this; }  // 二维向量运算，累加operator
  Vec2& operator-=(const Vec2& o) { x -= o.x; y -= o.y; return *this; }  // 二维向量运算，递减更新operator
  Vec2 operator-() const { return {-x, -y}; }  // 补充二维向量运算所需的参数或表达式

  double dot(const Vec2& o) const { return x * o.x + y * o.y; }  // 直接返回x * o.x + y * o.y
  double cross(const Vec2& o) const { return x * o.y - y * o.x; }  // 直接返回x * o.y - y * o.x
  double norm() const { return std::hypot(x, y); }  // 直接返回std::hypot(x, y)
  double norm2() const { return x * x + y * y; }  // 直接返回x * x + y * y
  double angle() const { return std::atan2(y, x); }  // 直接返回std::atan2(y, x)
  Vec2 normalized() const {  // 声明接口，用于二维向量运算
    const double n = norm();  // 二维向量运算，设置n
    return n > 1e-12 ? Vec2{x / n, y / n} : Vec2{1.0, 0.0};  // 二维向量运算，返回按条件选出的结果
  }  // 结束normalized函数
  Vec2 perp() const { return {-y, x}; }              // +90 deg  // 声明perp，用于二维向量运算
  Vec2 rotated(double a) const {  // 声明接口，用于二维向量运算
    const double c = std::cos(a), s = std::sin(a);  // 二维向量运算，设置c
    return {x * c - y * s, x * s + y * c};  // 二维向量运算，返回表达式的计算结果
  }  // 结束rotated函数
};  // 结束结构体定义（二维向量运算）

inline double dist(const Vec2& a, const Vec2& b) { return (a - b).norm(); }  // 直接返回(a - b).norm()

// ----------------------------------------------------------------------------- Pose2
struct Pose2 {  // 定义Pose2，用于平面位姿
  double x{0.0};  // 声明x，用于平面位姿
  double y{0.0};  // 声明y，用于平面位姿
  double yaw{0.0};  // 声明平面航向角，用于平面位姿
  Vec2 pos() const { return {x, y}; }  // 声明pos，用于平面位姿
  Vec2 dir() const { return {std::cos(yaw), std::sin(yaw)}; }  // 声明dir，用于平面位姿
};  // 结束结构体定义（平面位姿）

struct Twist {  // 定义Twist，用于平面速度
  double vx{0.0};  // m/s, chassis forward  // 声明速度的X分量，用于平面速度
  double vy{0.0};  // m/s, chassis left  // 声明速度的Y分量，用于平面速度
  double wz{0.0};  // rad/s  // 声明绕竖轴的角速度，用于平面速度
};  // 结束结构体定义（平面速度）

// ----------------------------------------------------------------------------- box
// Oriented 2D box used as one cell of a safe flight corridor.
struct Box2 {  // 定义Box2，用于走廊矩形
  Vec2 c{};          // centre  // 声明c，用于走廊矩形
  double theta{0};   // orientation of the local x axis  // 声明theta，用于走廊矩形
  double hw{0};      // half extent along local x  // 声明hw，用于走廊矩形
  double hh{0};      // half extent along local y  // 声明hh，用于走廊矩形

  Vec2 toLocal(const Vec2& p) const { return (p - c).rotated(-theta); }  // 声明toLocal，用于走廊矩形
  Vec2 toWorld(const Vec2& p) const { return p.rotated(theta) + c; }  // 声明toWorld，用于走廊矩形
  bool contains(const Vec2& p, double margin = 0.0) const {  // 声明接口，用于走廊矩形
    const Vec2 l = toLocal(p);  // 走廊矩形，设置l
    return std::abs(l.x) <= hw - margin && std::abs(l.y) <= hh - margin;  // 走廊矩形，返回绝对值相关的判定或计算结果
  }  // 结束走廊矩形的当前作用域
  double depth(const Vec2& p) const {  // positive inside  // 声明接口，用于走廊矩形
    const Vec2 l = toLocal(p);  // 走廊矩形，设置l
    return std::min(hw - std::abs(l.x), hh - std::abs(l.y));  // 走廊矩形，返回候选值中的较小值
  }  // 结束depth函数
  double area() const { return 4.0 * hw * hh; }  // 直接返回4.0 * hw * hh
  bool valid() const { return hw > 1e-6 && hh > 1e-6; }  // 直接返回hw > 1e-6 && hh > 1e-6
};  // 结束结构体定义（走廊矩形）

// ----------------------------------------------------------------------------- trajectory
// One sample of a time-parameterised trajectory, expressed in the map frame.
struct TrajectoryPoint {  // 定义TrajectoryPoint，用于轨迹采样
  double t{0};      // s  // 声明t，用于轨迹采样
  double s{0};      // arc length from trajectory start, m  // 声明s，用于轨迹采样
  double x{0}, y{0};  // 声明x，用于轨迹采样
  double yaw{0};  // 声明平面航向角，用于轨迹采样
  double vx{0}, vy{0};   // world frame velocity, m/s  // 声明速度的X分量，用于轨迹采样
  double ax{0}, ay{0};   // world frame acceleration, m/s^2  // 声明ax，用于轨迹采样
  double v{0};           // |v|  // 声明v，用于轨迹采样
  double kappa{0};       // signed curvature, 1/m  // 声明有符号曲率，用于轨迹采样
  double yaw_rate{0};    // rad/s  // 声明航向角速度，用于轨迹采样
};  // 结束结构体定义（轨迹采样）

// ----------------------------------------------------------------------------- tunnel
struct TunnelSpec {  // 定义TunnelSpec，用于隧道几何
  int id{-1};  // 声明隧道标识，用于隧道几何
  std::string name;  // 声明名称，用于隧道几何
  Vec2 p0{};                 // mouth A (centre of the 0.80 m opening)  // 声明p0，用于隧道几何
  Vec2 p1{};                 // mouth B  // 声明p1，用于隧道几何
  double width{0.80};        // clear width, m  // 声明通道净宽（米），用于隧道几何
  double clearance{0.30};    // clear height, m  // 声明顶部净空（米），用于隧道几何
  double speed_limit{2.5};   // m/s  // 声明速度上限，用于隧道几何
  bool bidirectional{true};  // 声明是否允许双向通过，用于隧道几何
  double hold{0.0};          // optional dwell at the far mouth, s  // 声明hold，用于隧道几何
  double length() const { return dist(p0, p1); }  // 直接返回长度（米）
  Vec2 axis() const { return (p1 - p0).normalized(); }  // 声明通道轴向，用于隧道几何
  Vec2 mouthA() const { return p0; }  // 声明mouthA，用于隧道几何
  Vec2 mouthB() const { return p1; }  // 声明mouthB，用于隧道几何
};  // 结束结构体定义（隧道几何）

// ----------------------------------------------------------------------------- plan
struct PlanRequest {  // 定义PlanRequest，用于规划请求
  Pose2 start;              // current robot pose (map frame)  // 声明起点，用于规划请求
  Vec2 entry{};             // tunnel mouth the robot will enter  // 声明入口，用于规划请求
  Vec2 exit{};              // tunnel mouth the robot will leave through  // 声明出口，用于规划请求
  double v_entry{0.0};      // desired speed at the entry mouth, m/s  // 声明v_entry，用于规划请求
  double v_exit{0.0};       // desired speed at the exit mouth, m/s  // 声明期望出口速度，用于规划请求
  double approach_len{6.0}; // length of the pre-tunnel lead-in path  // 声明approach_len，用于规划请求
  double exit_len{3.0};     // length of the post-tunnel lead-out path  // 声明exit_len，用于规划请求
  bool reverse{false};      // traverse from p1 to p0  // 声明是否交换两端通行方向，用于规划请求
};  // 结束结构体定义（规划请求）

struct PlanStats {  // 定义PlanStats，用于规划统计
  int iterations{0};  // 声明iterations，用于规划统计
  double solve_ms{0.0};  // 声明求解耗时（毫秒），用于规划统计
  double path_len{0.0};  // 声明折线路程，用于规划统计
  double traj_len{0.0};  // 声明轨迹总长，用于规划统计
  double duration{0.0};  // 声明预计时长（秒），用于规划统计
  double min_clearance{kInf};  // 声明最小间隙（米），用于规划统计
  double max_lat_accel{0.0};  // 声明max_lat_accel，用于规划统计
  double max_jerk{0.0};  // 声明max_jerk，用于规划统计
  // free half-width minus the robot half-width: the lateral error the bore tolerates.
  double lateral_budget{0.0};  // 声明单侧横向余量，用于规划统计
  double exit_lead{0.0};      // straight run after the far mouth, metres  // 声明出口外延距离（米），用于规划统计
  int corridor_boxes{0};  // 声明corridor_boxes，用于规划统计
  bool corridor_ok{false};  // 声明走廊校验结果，用于规划统计
  bool collision_free{false};  // 声明外廓检查结果，用于规划统计
  std::string backend;      // "profile" | "min_snap"  // 声明backend，用于规划统计
};  // 结束结构体定义（规划统计）

struct PlanResult {  // 定义PlanResult，用于规划结果
  bool success{false};  // 声明是否成功，用于规划结果
  std::string reason;  // 声明原因说明，用于规划结果
  std::vector<TrajectoryPoint> traj;  // 声明带时标的轨迹，用于规划结果
  std::vector<Box2> corridor;  // 声明走廊矩形集合，用于规划结果
  std::vector<Vec2> path;  // 声明路径，用于规划结果
  PlanStats stats;  // 声明规划统计量，用于规划结果
};  // 结束结构体定义（规划结果）

// ----------------------------------------------------------------------------- params
struct PlannerParams {  // 定义PlannerParams，用于规划约束
  // search
  double min_clearance{0.02};      // hard reject in A*  // 声明最小间隙（米），用于规划约束
  double safety_margin{0.02};      // extra margin kept from walls  // 声明额外安全间隙，用于规划约束
  double clearance_weight{0.5};    // soft repulsion strength  // 声明clearance_weight，用于规划约束
  double clearance_radius{0.10};   // soft cost = w/(r + d)  // 声明clearance_radius，用于规划约束
  double robot_inscribed{0.30};    // half of the narrow side of the footprint  // 声明robot_inscribed，用于规划约束
  double robot_half_len{0.35};     // half of the long side  // 声明robot_half_len，用于规划约束
  // corridor
  double box_max_half{0.45};       // max half extent of one SFC box  // 声明走廊矩形最大半边长，用于规划约束
  double box_overlap{0.6};         // fraction of overlap with the next box  // 声明走廊矩形重叠比例，用于规划约束
  // trajectory
  double v_max{2.5};  // 声明速度上限，用于规划约束
  double a_lat_max{4.0};  // 声明横向加速度上限，用于规划约束
  double a_long_max{3.5};  // 声明纵向加速度上限，用于规划约束
  double a_decel_max{4.5};  // 声明制动减速度上限，用于规划约束
  double jerk_max{25.0};  // 声明加加速度上限，用于规划约束
  double yaw_rate_max{3.0};  // 声明角速度上限，用于规划约束
  double sample_dt{0.01};  // 声明采样周期，用于规划约束
  bool prefer_min_snap{false};  // 声明prefer_min_snap，用于规划约束
  // geometry of the robot for collision checks
  double half_width{0.33};         // folded lateral half-extent, see docs  // 声明横向半宽，用于规划约束
  double half_length{0.30};  // 声明纵向半长，用于规划约束
  double start_tolerance{0.35};    // max distance between start pose and lead-in  // 声明start_tolerance，用于规划约束
};  // 结束结构体定义（规划约束）

struct TrackerParams {  // 定义TrackerParams，用于跟踪参数
  double kp_lat{6.0};        // 1/s^2  // 声明横向比例增益，用于跟踪参数
  double kd_lat{2.0};        // 1/s  // 声明横向微分增益，用于跟踪参数
  double kp_long{2.0};       // progress correction, 1/s  // 声明纵向比例增益，用于跟踪参数
  double max_lat_cmd{1.2};   // m/s  // 声明横向命令上限，用于跟踪参数
  double max_long_cmd{2.8};  // m/s  // 声明纵向命令上限，用于跟踪参数
  double max_yaw_rate{3.0};  // 声明角速度上限，用于跟踪参数
  double lookahead{0.35};    // m, used for yaw reference  // 声明前视距离，用于跟踪参数
  double lat_abort{0.12};    // m, abort threshold inside the tunnel  // 声明横偏中止阈值，用于跟踪参数
  double progress_reset{1.5};// m, re-sync threshold  // 声明progress_reset，用于跟踪参数
  double kp_yaw{2.0};  // 声明航向比例增益，用于跟踪参数
  double max_acc_lat{6.0};  // 声明max_acc_lat，用于跟踪参数
  double brake_decel{4.5};  // 声明制动减速度，用于跟踪参数
};  // 结束结构体定义（跟踪参数）

}  // namespace tnav  // 结束命名空间
