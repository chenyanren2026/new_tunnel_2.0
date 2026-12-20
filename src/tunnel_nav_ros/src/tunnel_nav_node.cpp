// Copyright 2026 tunnel_nav authors. Apache-2.0.
//
// tunnel_nav_node: one node that owns the whole bore traversal.
//
// Why one node and not a Nav2 plugin chain: the manoeuvre is a commitment. It
// has to fold the gimbal, check that it can still see a clean ROI, lock a
// trajectory, leave Nav2's global planner out of the loop for 2-3 metres and
// then hand control back -- all inside a 1-2 s window. Splitting that across a
// planner plugin, a controller plugin and a behaviour tree makes the commit
// point impossible to reason about, so the sequence lives here.
//
// Integration (see docs/INTEGRATION.md):
//   * game logic -> action  /tunnel_nav/traverse_tunnel
//   * a "path preview" for Nav2 -> service /tunnel_nav/plan_tunnel
//   * RViz: /tunnel_nav/trajectory, /tunnel_nav/corridor, /tunnel_nav/status
#include <tf2_ros/buffer.h>  // 引入buffer的声明
#include <tf2_ros/transform_listener.h>  // 引入transform_listener的声明

#include <algorithm>  // 引入algorithm的声明
#include <chrono>  // 引入chrono的声明
#include <cstdint>  // 引入cstdint的声明
#include <cmath>  // 引入cmath的声明
#include <map>  // 引入map的声明
#include <memory>  // 引入memory的声明
#include <mutex>  // 引入mutex的声明
#include <stdexcept>  // 引入stdexcept的声明
#include <string>  // 引入string的声明
#include <vector>  // 引入vector的声明

#include "geometry_msgs/msg/point.hpp"  // 引入point的声明
#include "geometry_msgs/msg/twist.hpp"  // 引入twist的声明
#include "nav2_msgs/action/navigate_to_pose.hpp"  // 引入navigate_to_pose的声明
#include "nav_msgs/msg/odometry.hpp"  // 引入odometry的声明
#include "nav_msgs/msg/path.hpp"  // 引入path的声明
#include "rclcpp/rclcpp.hpp"  // 引入rclcpp的声明
#include "rclcpp_action/rclcpp_action.hpp"  // 引入rclcpp_action的声明
#include "std_msgs/msg/bool.hpp"  // 引入bool的声明
#include "std_msgs/msg/float64.hpp"  // 引入float64的声明
#include "tunnel_nav_core/planner.hpp"  // 引入planner的声明
#include "tunnel_nav_core/tracker.hpp"  // 引入tracker的声明
#include "tunnel_nav_core/yaml_lite.hpp"  // 引入yaml_lite的声明
#include "tunnel_nav_msgs/action/tunnel_traverse.hpp"  // 引入tunnel_traverse的声明
#include "tunnel_nav_msgs/msg/tunnel_status.hpp"  // 引入tunnel_status的声明
#include "tunnel_nav_msgs/srv/plan_tunnel.hpp"  // 引入plan_tunnel的声明
#include "visualization_msgs/msg/marker_array.hpp"  // 引入marker_array的声明

namespace tnav_ros {  // 限定符号作用域

using Traverse = tunnel_nav_msgs::action::TunnelTraverse;  // 为后续声明引入简写类型名
using GoalHandle = rclcpp_action::ServerGoalHandle<Traverse>;  // 为后续声明引入简写类型名
using NavigateToPose = nav2_msgs::action::NavigateToPose;  // 为后续声明引入简写类型名

enum class State { kIdle, kApproach, kFolding, kGate, kTransit, kExit, kAborted };  // 定义class，用于状态与姿态转换

const char* stateName(State s) {  // 定义函数，用于状态与姿态转换
  switch (s) {  // 按当前状态选择处理分支
    case State::kIdle: return "IDLE";  // 匹配kIdle状态并执行对应处理
    case State::kApproach: return "APPROACH";  // 匹配kApproach状态并执行对应处理
    case State::kFolding: return "FOLDING";  // 匹配kFolding状态并执行对应处理
    case State::kGate: return "GATE";  // 匹配kGate状态并执行对应处理
    case State::kTransit: return "TRANSIT";  // 匹配kTransit状态并执行对应处理
    case State::kExit: return "EXIT";  // 匹配kExit状态并执行对应处理
    case State::kAborted: return "ABORTED";  // 匹配kAborted状态并执行对应处理
  }  // 结束状态分派
  return "?";  // 状态与姿态转换，返回"?"
}  // 结束stateName函数

double yawOf(const geometry_msgs::msg::Quaternion& q) {  // 定义函数，用于状态与姿态转换
  return std::atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z));  // 状态与姿态转换，返回由向量方向求得的航向角
}  // 结束yawOf函数

geometry_msgs::msg::Point toPoint(const tnav::Vec2& p) {  // 定义函数，用于状态与姿态转换
  geometry_msgs::msg::Point m;  // 声明m，用于状态与姿态转换
  m.x = p.x;  // 状态与姿态转换，设置m.x
  m.y = p.y;  // 状态与姿态转换，设置m.y
  m.z = 0.0;  // 将z设为0.0，用于状态与姿态转换
  return m;  // 状态与姿态转换，返回m
}  // 结束toPoint函数

geometry_msgs::msg::Quaternion toQuat(double yaw) {  // 定义函数，用于状态与姿态转换
  geometry_msgs::msg::Quaternion q;  // 声明q，用于状态与姿态转换
  q.x = 0.0;  // 将x设为0.0，用于状态与姿态转换
  q.y = 0.0;  // 将y设为0.0，用于状态与姿态转换
  q.z = std::sin(yaw * 0.5);  // 状态与姿态转换，计算q.z
  q.w = std::cos(yaw * 0.5);  // 状态与姿态转换，计算q.w
  return q;  // 状态与姿态转换，返回q
}  // 结束toQuat函数

}  // namespace tnav_ros  // 结束命名空间

// The helpers and aliases above live in tnav_ros; the node class itself is at
// global scope (and so are its out-of-line member definitions).
using tnav_ros::GoalHandle;  // 为后续声明引入简写类型名
using tnav_ros::NavigateToPose;  // 为后续声明引入简写类型名
using tnav_ros::State;  // 为后续声明引入简写类型名
using tnav_ros::Traverse;  // 为后续声明引入简写类型名
using tnav_ros::stateName;  // 为后续声明引入简写类型名
using tnav_ros::toPoint;  // 为后续声明引入简写类型名
using tnav_ros::toQuat;  // 为后续声明引入简写类型名
using tnav_ros::yawOf;  // 为后续声明引入简写类型名

class TunnelNavNode : public rclcpp::Node {  // 定义TunnelNavNode，用于节点接口别名
 public:  // 以下接口对调用者开放
  TunnelNavNode() : Node("tunnel_nav") {  // 初始化穿洞节点，私有接口名将以节点名为前缀
    using std::placeholders::_1;  // 为后续声明引入简写类型名
    using std::placeholders::_2;  // 为后续声明引入简写类型名

    // ---- parameters
    const std::string map_yaml = declare_parameter("map_yaml", std::string(""));  // 声明并配置地图描述文件
    const std::string tunnels_yaml = declare_parameter("tunnels_yaml", std::string(""));  // 声明并配置隧道表路径
    map_frame_ = declare_parameter("map_frame", std::string("map"));  // 声明并配置地图坐标系
    base_frame_ = declare_parameter("base_frame", std::string("chassis"));  // 声明并配置车体坐标系
    const std::string odom_topic = declare_parameter("odom_topic", std::string("odom"));  // 声明并配置odom_topic
    const std::string cmd_topic = declare_parameter("cmd_vel_topic", std::string("cmd_vel_tunnel"));  // 声明并配置cmd_vel_topic
    fold_topic_ = declare_parameter("fold_topic", std::string("/gimbal_fold/cmd_pos"));  // 声明并配置fold_topic
    fold_state_topic_ = declare_parameter("fold_state_topic", std::string("/gimbal_fold/state"));  // 声明并配置fold_state_topic
    lock_topic_ = declare_parameter("lock_topic", std::string("tunnel_lock"));  // 声明并配置lock_topic
    const double rate_hz = declare_parameter("control_rate", 50.0);  // 声明并配置control_rate
    gate_tolerance_ = declare_parameter("gate_tolerance", 0.30);  // 声明并配置接管距离容差
    gate_yaw_tolerance_ = declare_parameter("gate_yaw_tolerance", 0.25);  // 声明并配置接管角度容差
    fold_timeout_ = declare_parameter("fold_timeout", 3.0);  // 声明并配置fold_timeout
    fold_tolerance_ = declare_parameter("fold_tolerance", 0.05);  // 声明并配置fold_tolerance
    fold_settle_ = declare_parameter("fold_settle", 0.20);  // 声明并配置fold_settle
    require_fold_feedback_ = declare_parameter("require_fold_feedback", true);  // 声明并配置require_fold_feedback
    exit_lead_ = declare_parameter("exit_lead", 3.0);  // 声明并配置出口外延距离（米）
    v_exit_ = declare_parameter("v_exit", 1.2);  // 声明并配置期望出口速度
    lateral_abort_ = declare_parameter("lateral_abort", 0.13);  // 声明并配置lateral_abort
    plan_refresh_ = declare_parameter("plan_refresh", 0.50);  // 声明并配置plan_refresh
    max_plan_age_ = declare_parameter("max_plan_age", 0.60);  // 声明并配置max_plan_age
    use_nav2_for_approach_ = declare_parameter("use_nav2_for_approach", true);  // 声明并配置use_nav2_for_approach

    // ---- map + tunnels
    grid_ = std::make_shared<tnav::OccupancyGrid>();  // 读取节点配置，设置占据栅格
    std::string err;  // 声明err，用于读取节点配置
    if (map_yaml.empty() || !grid_->load(map_yaml, &err)) {  // 准备地图和定位，判断容器是否为空
      RCLCPP_FATAL(get_logger(), "cannot load map '%s': %s", map_yaml.c_str(), err.c_str());  // 输出诊断信息，记录准备地图和定位的情况
      throw std::runtime_error("map load failed");  // 抛出异常，说明准备地图和定位失败的原因
    }  // 结束条件分支（准备地图和定位）
    robot_height_ = declare_parameter("robot_height", 0.441);  // 声明并配置robot_height
    kp_lat_ = declare_parameter("kp_lat", 6.0);  // 声明并配置横向比例增益
    kd_lat_ = declare_parameter("kd_lat", 2.0);  // 声明并配置横向微分增益
    kp_long_ = declare_parameter("kp_long", 2.0);  // 声明并配置纵向比例增益
    kp_yaw_ = declare_parameter("kp_yaw", 2.0);  // 声明并配置航向比例增益
    max_lat_cmd_ = declare_parameter("max_lat_cmd", 1.2);  // 声明并配置横向命令上限
    max_long_cmd_ = declare_parameter("max_long_cmd", 2.8);  // 声明并配置纵向命令上限
    max_yaw_rate_ = declare_parameter("max_yaw_rate", 3.0);  // 声明并配置角速度上限
    pp_ = plannerParams();  // 把节点参数转换为内核所需的结构体
    planner_.configure(pp_, grid_);  // 传入静态地图，由规划器预先构建距离场
    loadTunnels(tunnels_yaml);  // 读取每条通道的端点、宽度和通行约束
    RCLCPP_INFO(get_logger(), "loaded %zu bores from '%s'", tunnels_.size(), tunnels_yaml.c_str());  // 输出诊断信息，记录准备地图和定位的情况

    // ---- ROS plumbing
    tf_buffer_ = std::make_unique<tf2_ros::Buffer>(get_clock());  // 准备地图和定位，设置tf_buffer_
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);  // 准备地图和定位，设置tf_listener_
    cmd_pub_ = create_publisher<geometry_msgs::msg::Twist>(cmd_topic, 10);  // 创建独立穿洞速度输出，由仲裁器接收
    fold_pub_ = create_publisher<std_msgs::msg::Float64>(fold_topic_, 10);  // 创建发布端，用于连接话题与回调
    lock_pub_ = create_publisher<std_msgs::msg::Bool>(lock_topic_, 10);  // 创建发布端，用于连接话题与回调
    status_pub_ = create_publisher<tunnel_nav_msgs::msg::TunnelStatus>("~/status", 10);  // 建立供外部持续观察的穿洞状态话题
    traj_pub_ = create_publisher<nav_msgs::msg::Path>("~/trajectory", 1);  // 提供锁定后的参考路径用于可视化
    corridor_pub_ = create_publisher<visualization_msgs::msg::MarkerArray>("~/corridor", 1);  // 为每个走廊矩形发布可视化标记
    fold_sub_ = create_subscription<std_msgs::msg::Float64>(  // 注册订阅回调，用于连接话题与回调
        fold_state_topic_, 10, [this](std_msgs::msg::Float64::SharedPtr m) { fold_state_ = m->data; });  // 连接话题与回调，设置fold_state_
    odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(  // 注册订阅回调，用于连接话题与回调
        odom_topic, 20, [this](nav_msgs::msg::Odometry::SharedPtr m) {  // 补充连接话题与回调所需的参数或表达式
          body_vel_.vx = m->twist.twist.linear.x;  // 连接话题与回调，设置速度的X分量
          body_vel_.vy = m->twist.twist.linear.y;  // 连接话题与回调，设置速度的Y分量
          body_vel_.wz = m->twist.twist.angular.z;  // 连接话题与回调，设置绕竖轴的角速度
          odom_stamp_ = now();  // 读取当前时刻，用于连接话题与回调
        });  // 结束捕获当前对象的回调

    service_ = create_service<tunnel_nav_msgs::srv::PlanTunnel>(  // 注册只预览路径的服务，调用后不开始跟踪
        "~/plan_tunnel", [this](const std::shared_ptr<tunnel_nav_msgs::srv::PlanTunnel::Request> req,  // 提供注册规划服务与穿洞动作所需的文本内容
                                std::shared_ptr<tunnel_nav_msgs::srv::PlanTunnel::Response> res) {  // 指定注册规划服务与穿洞动作所用的数据类型和参数
          planService(req, res);  // 调用planService完成注册规划服务与穿洞动作中的当前步骤
        });  // 结束捕获当前对象的回调

    action_server_ = rclcpp_action::create_server<Traverse>(  // 注册包含目标、取消和执行回调的穿洞动作
        this, "~/traverse_tunnel",  // 补充注册规划服务与穿洞动作所需的参数或表达式
        [this](const rclcpp_action::GoalUUID&, std::shared_ptr<const Traverse::Goal> goal) {  // 补充注册规划服务与穿洞动作所需的参数或表达式
          return goalAccepted(goal);  // 注册规划服务与穿洞动作，返回goalAccepted(goal)
        },  // 结束捕获当前对象的回调
        [this](const std::shared_ptr<GoalHandle>) { return rclcpp_action::CancelResponse::ACCEPT; },  // 补充注册规划服务与穿洞动作所需的参数或表达式
        [this](const std::shared_ptr<GoalHandle> h) { goalHandle_ = h; startTraverse(); });  // 注册规划服务与穿洞动作，设置goalHandle_

    if (use_nav2_for_approach_) {  // 连接接近段导航与定时器，检查use_nav2_for_approach_是否成立
      nav2_client_ = rclcpp_action::create_client<NavigateToPose>(this, "navigate_to_pose");  // 接入普通导航动作，服务端可由EasyNav兼容桥提供
    }  // 结束条件分支（连接接近段导航与定时器）

    timer_ = create_wall_timer(std::chrono::milliseconds(static_cast<int>(1000.0 / std::max(5.0, rate_hz))),  // 根据配置频率设置周期，使用墙钟定时器调度状态机
                               [this]() { tick(); });  // 补充连接接近段导航与定时器所需的参数或表达式
  }  // 结束TunnelNavNode函数

 private:  // 以下细节仅在类内部访问
  // ---------------------------------------------------------------- config
  tnav::PlannerParams plannerParams() {  // 定义函数，用于组装内核规划参数
    tnav::PlannerParams p;  // 声明p，用于组装内核规划参数
    p.half_length = declare_parameter("footprint_half_length", 0.30);  // 声明并配置footprint_half_length
    p.half_width = declare_parameter("footprint_half_width", 0.33);  // 声明并配置footprint_half_width
    p.robot_inscribed = declare_parameter("footprint_inscribed", 0.30);  // 声明并配置footprint_inscribed
    p.safety_margin = declare_parameter("safety_margin", 0.02);  // 声明并配置额外安全间隙
    p.v_max = declare_parameter("v_max", 2.5);  // 声明并配置速度上限
    p.a_lat_max = declare_parameter("a_lat_max", 4.0);  // 声明并配置横向加速度上限
    p.a_long_max = declare_parameter("a_long_max", 3.5);  // 声明并配置纵向加速度上限
    p.a_decel_max = declare_parameter("a_decel_max", 4.5);  // 声明并配置制动减速度上限
    p.jerk_max = declare_parameter("jerk_max", 25.0);  // 声明并配置加加速度上限
    p.yaw_rate_max = declare_parameter("yaw_rate_max", 3.0);  // 声明并配置角速度上限
    p.box_max_half = declare_parameter("corridor_box_max_half", 0.45);  // 声明并配置corridor_box_max_half
    p.box_overlap = declare_parameter("corridor_box_overlap", 0.6);  // 声明并配置corridor_box_overlap
    p.clearance_weight = declare_parameter("clearance_weight", 0.5);  // 声明并配置clearance_weight
    p.clearance_radius = declare_parameter("clearance_radius", 0.10);  // 声明并配置clearance_radius
    return p;  // 组装内核规划参数，返回p
  }  // 结束plannerParams函数

  void loadTunnels(const std::string& path) {  // 定义函数，用于读取隧道表
    tnav::Yaml y;  // 声明y，用于读取隧道表
    std::string err;  // 声明err，用于读取隧道表
    if (path.empty() || !tnav::Yaml::loadFile(path, &y, &err)) {  // 读取隧道表，判断容器是否为空
      RCLCPP_ERROR(get_logger(), "cannot load tunnels.yaml '%s': %s", path.c_str(), err.c_str());  // 输出诊断信息，记录读取隧道表的情况
      return;  // 结束本次调用（读取隧道表）
    }  // 结束条件分支（读取隧道表）
    const tnav::Yaml* seq = y.find("tunnels");  // 读取隧道表，设置seq
    if (seq == nullptr || seq->seq().empty()) {  // 读取隧道表，判断容器是否为空
      RCLCPP_ERROR(get_logger(), "tunnels.yaml has no 'tunnels' sequence");  // 输出诊断信息，记录读取隧道表的情况
      return;  // 结束本次调用（读取隧道表）
    }  // 结束条件分支（读取隧道表）
    for (const auto& e : seq->seq()) {  // 逐个读取seq->seq(中的元素以读取隧道表
      tnav::TunnelSpec t;  // 声明t，用于读取隧道表
      t.id = static_cast<int>(tunnels_.size());  // 读取隧道表，设置隧道标识
      auto s = [&](const char* k, const std::string& def) { return e.str(k, def); };  // 定义局部回调，用于读取隧道表
      auto d = [&](const char* k, double def) { return e.num(k, def); };  // 定义局部回调，用于读取隧道表
      t.name = s("id", "tunnel");  // 读取隧道表，设置名称
      t.p0 = tnav::Vec2(d("x0", 0.0), d("y0", 0.0));  // 读取隧道表，设置t.p0
      t.p1 = tnav::Vec2(d("x1", 0.0), d("y1", 0.0));  // 读取隧道表，设置t.p1
      t.width = d("width", 0.75);  // 读取隧道表，设置通道净宽（米）
      t.clearance = d("clearance", 0.30);  // 读取隧道表，设置顶部净空（米）
      t.speed_limit = d("speed_limit", pp_.v_max);  // 读取隧道表，设置速度上限
      t.bidirectional = e.flag("bidirectional", true);  // 读取隧道表，设置是否允许双向通过
      tunnels_.push_back(t);  // 向序列末尾追加元素，用于读取隧道表
      fold_deg_[t.name] = d("fold_angle", -1.45);  // 读取隧道表，设置fold_deg_
      RCLCPP_INFO(get_logger(), "bore %d '%s': %.2f m, width %.2f, clearance %.2f, fold %.2f rad", t.id,  // 输出诊断信息，记录读取隧道表的情况
                  t.name.c_str(), t.length(), t.width, t.clearance, fold_deg_[t.name]);  // 调用t.name.c_str完成读取隧道表中的当前步骤
    }  // 结束遍历（读取隧道表）
  }  // 结束loadTunnels函数

  const tnav::TunnelSpec* findTunnel(const std::string& id) const {  // 定义函数，用于按标识查找通道
    for (const auto& t : tunnels_) {  // 逐个读取tunnels_中的元素以按标识查找通道
      if (t.name == id) return &t;  // 按标识查找通道，满足条件则提前返回
    }  // 结束遍历（按标识查找通道）
    return nullptr;  // 按标识查找通道，返回nullptr
  }  // 结束findTunnel函数

  bool lookPose(tnav::Pose2* out) {  // 定义函数，用于查询地图系位姿
    try {  // 为查询地图系位姿设置异常处理范围
      const auto tf = tf_buffer_->lookupTransform(map_frame_, base_frame_, tf2::TimePointZero);  // 查询坐标系变换，用于查询地图系位姿
      out->x = tf.transform.translation.x;  // 查询地图系位姿，设置x
      out->y = tf.transform.translation.y;  // 查询地图系位姿，设置y
      out->yaw = yawOf(tf.transform.rotation);  // 查询地图系位姿，设置平面航向角
      return true;  // 查询地图系位姿，返回是
    } catch (const std::exception&) {  // 捕获异常并进入错误处理分支
      return false;  // 查询地图系位姿，返回否
    }  // 结束异常处理
  }  // 结束lookPose函数

  // ------------------------------------------------------------- service
  void planService(const std::shared_ptr<tunnel_nav_msgs::srv::PlanTunnel::Request> req,  // 选择规划起点，构建路径和统计响应
                   std::shared_ptr<tunnel_nav_msgs::srv::PlanTunnel::Response> res) {  // 指定确定预览起点所用的数据类型和参数
    const tnav::TunnelSpec* t = findTunnel(req->tunnel_id);  // 确定预览起点，设置t
    if (t == nullptr) {  // 确定预览起点，检查对象是否可用
      res->success = false;  // 将是否成功置为假（确定预览起点）
      res->message = "unknown tunnel '" + req->tunnel_id + "'";  // 确定预览起点，计算可读的状态或原因
      return;  // 结束本次调用（确定预览起点）
    }  // 结束条件分支（确定预览起点）
    tnav::Pose2 start;  // 声明起点，用于确定预览起点
    if (req->use_current_pose) {  // 确定预览起点，检查req->是否通过TF获取起点是否成立
      if (!lookPose(&start)) {  // 检查lookPose是否返回否，决定如何继续确定预览起点
        res->success = false;  // 将是否成功置为假（确定预览起点）
        res->message = "no map->base transform";  // 确定预览起点，设置可读的状态或原因
        return;  // 结束本次调用（确定预览起点）
      }  // 结束条件分支（确定预览起点）
    } else {  // 确定预览起点，处理其余情况
      start.x = 0.0;  // 将x设为0.0，用于确定预览起点
      start.y = 0.0;  // 将y设为0.0，用于确定预览起点
      start.yaw = 0.0;  // 将平面航向角设为0.0，用于确定预览起点
    }  // 结束构造规划响应的当前作用域
    const tnav::PlanResult r = planner_.planThroughTunnel(  // 生成指定通道的路径和时序轨迹，用于构造规划响应
        start, *t, req->reverse, req->exit_lead > 0.0f ? req->exit_lead : exit_lead_, req->v_exit > 0.0f ? req->v_exit : v_exit_);  // 补充构造规划响应所需的参数或表达式
    res->success = r.success;  // 构造规划响应，设置是否成功
    res->message = r.success ? "ok" : r.reason;  // 构造规划响应，根据条件选取res->message
    res->duration = static_cast<float>(r.stats.duration);  // 构造规划响应，设置预计时长（秒）
    res->length = static_cast<float>(r.stats.path_len);  // 构造规划响应，设置长度（米）
    res->min_clearance = static_cast<float>(r.stats.min_clearance);  // 构造规划响应，设置最小间隙（米）
    res->solve_ms = static_cast<float>(r.stats.solve_ms);  // 构造规划响应，设置求解耗时（毫秒）
    if (r.success) res->path = pathMsg(r.traj, *t);  // 构造规划响应，判断是否进入该分支
  }  // 结束lookPose函数

  // ------------------------------------------------------------- action
  rclcpp_action::GoalResponse goalAccepted(const std::shared_ptr<const Traverse::Goal> goal) {  // 定义函数，用于判断是否接收穿洞请求
    if (findTunnel(goal->tunnel_id) == nullptr) {  // 判断是否接收穿洞请求，检查对象是否可用
      RCLCPP_WARN(get_logger(), "rejecting goal: unknown tunnel '%s'", goal->tunnel_id.c_str());  // 输出诊断信息，记录判断是否接收穿洞请求的情况
      return rclcpp_action::GoalResponse::REJECT;  // 判断是否接收穿洞请求，返回表达式的计算结果
    }  // 结束条件分支（判断是否接收穿洞请求）
    if (active_) {  // 判断是否接收穿洞请求，检查是否有正在执行的任务是否成立
      RCLCPP_WARN(get_logger(), "rejecting goal: a traversal is already running");  // 输出诊断信息，记录判断是否接收穿洞请求的情况
      return rclcpp_action::GoalResponse::REJECT;  // 判断是否接收穿洞请求，返回表达式的计算结果
    }  // 结束条件分支（判断是否接收穿洞请求）
    return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;  // 判断是否接收穿洞请求，返回表达式的计算结果
  }  // 结束goalAccepted函数

  void startTraverse() {  // 定义函数，用于初始化本轮动作
    const auto goal = goalHandle_->get_goal();  // 初始化本轮动作，设置目标
    tunnel_ = findTunnel(goal->tunnel_id);  // 初始化本轮动作，设置tunnel_
    reverse_ = goal->reverse;  // 初始化本轮动作，设置是否交换两端通行方向
    // An omitted speed_scale is 0.0 in the action goal. Treat that as full
    // speed (the field is documented as 0.5..1.0, not as a scale around zero).
    const double requested_scale = goal->speed_scale > 0.0f ? goal->speed_scale : 1.0;  // 动作字段为零时采用完整速度比例
    speed_scale_ = std::clamp(requested_scale, 0.3, 1.0);  // 把请求限制在三成到全速之间
    if (goal->lateral_tolerance > 0.0f) lateral_abort_ = goal->lateral_tolerance;  // 初始化本轮动作，判断是否进入该分支
    active_ = true;  // 将是否有正在执行的任务置为真（初始化本轮动作）
    aborted_ = false;  // 将是否中止置为假（初始化本轮动作）
    committed_ = false;  // 将是否已锁定轨迹置为假（初始化本轮动作）
    abort_reason_.clear();  // 清空上次保存的内容，用于初始化本轮动作
    nav_done_ = false;  // 将接近动作是否结束置为假（初始化本轮动作）
    nav_ok_ = false;  // 将接近动作是否成功置为假（初始化本轮动作）
    nav_goal_ready_ = false;  // 将接近目标是否就绪置为假（初始化本轮动作）
    nav_goal_pending_ = false;  // 将是否等待目标应答置为假（初始化本轮动作）
    cancelNavGoal();  // 撤销仍在执行的接近段导航请求
    started_ = now();  // 读取当前时刻，用于初始化本轮动作
    // entry mouth: the side the robot comes from
    const tnav::Vec2 entry = reverse_ ? tunnel_->mouthB() : tunnel_->mouthA();  // 计算门线接近目标，根据条件选取入口
    const tnav::Vec2 axis = tunnel_->axis() * (reverse_ ? -1.0 : 1.0);  // 计算门线接近目标，计算通道轴向
    // Use the planner's measured lead-in, not a fixed 2.9 m: on the north bore
    // there is only ~1.5 m of free room behind the mouth, and sending Nav2 to a
    // point behind that wall makes the later commit impossible.
    const double lead_in = planner_.gateLeadIn(*tunnel_, reverse_);  // 计算门线接近目标，设置入口前延伸距离
    if (lead_in < 0.75) {  // 计算门线接近目标，条件成立时中止当前任务
      abort("tunnel mouth is blocked on the approach side");  // 中止当前穿洞动作并报告失败原因
      return;  // 结束本次调用（计算门线接近目标）
    }  // 结束条件分支（计算门线接近目标）
    gate_ = entry - axis * lead_in;  // 沿洞轴从入口向外退回引入段的长度
    gate_yaw_ = axis.angle();  // 计算门线接近目标，设置接管航向
    setState(State::kApproach);  // 将穿洞状态切换到kApproach
    if (use_nav2_for_approach_) sendNavGoal(gate_, gate_yaw_);  // 计算门线接近目标，判断是否进入该分支
  }  // 结束startTraverse函数

  void sendNavGoal(const tnav::Vec2& p, double yaw) {  // 定义函数，用于发送接近目标
    if (!nav2_client_->wait_for_action_server(std::chrono::milliseconds(200))) {  // 检查nav2_client_->wait_for_action_server是否返回否，决定如何继续发送接近目标
      RCLCPP_WARN(get_logger(), "no navigate_to_pose server, driving the approach locally is not implemented");  // 输出诊断信息，记录发送接近目标的情况
      nav_goal_pending_ = false;  // 将是否等待目标应答置为假（发送接近目标）
      return;  // 结束本次调用（发送接近目标）
    }  // 结束条件分支（发送接近目标）
    NavigateToPose::Goal goal;  // 声明目标，用于发送接近目标
    goal.pose.header.frame_id = map_frame_;  // 发送接近目标，设置参考坐标系
    goal.pose.header.stamp = now();  // 读取当前时刻，用于发送接近目标
    goal.pose.pose.position = toPoint(p);  // 发送接近目标，设置goal.pose.pose.position
    goal.pose.pose.orientation = toQuat(yaw);  // 发送接近目标，设置goal.pose.pose.orientation
    // A new goal supersedes the previous one: wait for its response instead of
    // treating the old goal's result as the current one.
    nav_done_ = false;  // 将接近动作是否结束置为假（发送接近目标）
    nav_ok_ = false;  // 将接近动作是否成功置为假（发送接近目标）
    nav_goal_ready_ = false;  // 将接近目标是否就绪置为假（发送接近目标）
    nav_goal_pending_ = true;  // 将是否等待目标应答置为真（发送接近目标）
    nav2_client_->async_send_goal(goal, navOptions(++nav_goal_generation_));  // 调用async_send_goal完成发送接近目标中的当前步骤
  }  // 结束sendNavGoal函数

  rclcpp_action::Client<NavigateToPose>::SendGoalOptions navOptions(std::uint64_t generation) {  // 定义函数，用于按请求代次处理异步回调
    rclcpp_action::Client<NavigateToPose>::SendGoalOptions o;  // 声明o，用于按请求代次处理异步回调
    o.goal_response_callback = [this, generation](const rclcpp_action::ClientGoalHandle<NavigateToPose>::SharedPtr& h) {  // 定义局部回调，用于按请求代次处理异步回调
      if (generation != nav_goal_generation_) {  // 按请求代次处理异步回调，检查generation不等于nav_goal_generation_是否成立
        if (h) nav2_client_->async_cancel_goal(h);  // 按请求代次处理异步回调，判断是否进入该分支
        return;  // 结束本次调用（按请求代次处理异步回调）
      }  // 结束条件分支（按请求代次处理异步回调）
      nav_goal_pending_ = false;  // 将是否等待目标应答置为假（按请求代次处理异步回调）
      nav_goal_handle_ = h;  // 按请求代次处理异步回调，设置nav_goal_handle_
      nav_goal_ready_ = (h != nullptr);  // 按请求代次处理异步回调，设置接近目标是否就绪
      if (h == nullptr) {  // 按请求代次处理异步回调，检查对象是否可用
        RCLCPP_WARN(get_logger(), "Nav2 rejected the tunnel approach goal");  // 输出诊断信息，记录按请求代次处理异步回调的情况
      }  // 结束条件分支（按请求代次处理异步回调）
    };  // 结束按请求代次处理异步回调的当前作用域
    o.result_callback = [this, generation](const rclcpp_action::ClientGoalHandle<NavigateToPose>::WrappedResult& r) {  // 定义局部回调，用于按请求代次处理异步回调
      if (generation != nav_goal_generation_) return;  // 按请求代次处理异步回调，满足条件则提前返回
      nav_goal_ready_ = false;  // 将接近目标是否就绪置为假（按请求代次处理异步回调）
      nav_goal_pending_ = false;  // 将是否等待目标应答置为假（按请求代次处理异步回调）
      nav_goal_handle_.reset();  // 调用nav_goal_handle_.reset完成按请求代次处理异步回调中的当前步骤
      nav_done_ = true;  // 将接近动作是否结束置为真（按请求代次处理异步回调）
      nav_ok_ = (r.code == rclcpp_action::ResultCode::SUCCEEDED);  // 按请求代次处理异步回调，设置接近动作是否成功
    };  // 结束按请求代次处理异步回调的当前作用域
    return o;  // 按请求代次处理异步回调，返回o
  }  // 结束navOptions函数

  // Cancel the Nav2 approach goal once the gate is reached (or when the
  // traversal aborts). The twist_mux tunnel lock is the second half of the
  // handover: even if the cancel takes a moment to land, Nav2 is locked out
  // while the tunnel state machine owns the chassis.
  void cancelNavGoal() {  // 定义函数，用于取消接近目标
    ++nav_goal_generation_;  // 取消接近目标，递增nav_goal_generation_
    if (nav2_client_ && nav_goal_handle_) {  // 取消接近目标，检查nav2_client_ 且 nav_goal_handle_是否成立
      RCLCPP_INFO(get_logger(), "canceling Nav2 approach goal for the tunnel handover");  // 输出诊断信息，记录取消接近目标的情况
      nav2_client_->async_cancel_goal(nav_goal_handle_);  // 调用async_cancel_goal完成取消接近目标中的当前步骤
    }  // 结束条件分支（取消接近目标）
    nav_goal_handle_.reset();  // 调用nav_goal_handle_.reset完成取消接近目标中的当前步骤
    nav_goal_ready_ = false;  // 将接近目标是否就绪置为假（取消接近目标）
    nav_goal_pending_ = false;  // 将是否等待目标应答置为假（取消接近目标）
  }  // 结束cancelNavGoal函数

  void setTunnelLock(bool locked) {  // 定义函数，用于发布控制权状态
    std_msgs::msg::Bool m;  // 声明m，用于发布控制权状态
    m.data = locked;  // 发布控制权状态，设置m.data
    lock_pub_->publish(m);  // 发布当前消息，用于发布控制权状态
  }  // 结束setTunnelLock函数

  // ------------------------------------------------------------- FSM
  void tick() {  // 定义函数，用于按状态分派定时回调
    tnav::Pose2 pose;  // 声明pose，用于按状态分派定时回调
    const bool have_pose = lookPose(&pose);  // 按状态分派定时回调，设置have_pose
    if (have_pose) pose_ = pose;  // 按状态分派定时回调，判断是否进入该分支

    switch (state_) {  // 按当前状态选择处理分支
      case State::kIdle: break;  // 匹配kIdle状态并执行对应处理
      case State::kApproach: tickApproach(have_pose, pose); break;  // 匹配kApproach状态并执行对应处理
      case State::kFolding: tickFolding(); break;  // 匹配kFolding状态并执行对应处理
      case State::kGate: tickGate(have_pose, pose); break;  // 匹配kGate状态并执行对应处理
      case State::kTransit: tickTransit(have_pose, pose); break;  // 匹配kTransit状态并执行对应处理
      case State::kExit: tickExit(); break;  // 匹配kExit状态并执行对应处理
      case State::kAborted: break;  // 匹配kAborted状态并执行对应处理
    }  // 结束状态分派

    // twist_mux lock: keep Nav2 off the wire from the moment the gate is
    // reached until the exit sequence is over. The lock must be refreshed
    // faster than the 0.5 s mux timeout; if this node dies, the mux releases
    // the lock after the timeout and Nav2 can take over again.
    const bool tunnel_lock = state_ == State::kFolding || state_ == State::kGate ||  // 维护速度仲裁状态，设置tunnel_lock
                             state_ == State::kTransit || state_ == State::kExit;  // 补充维护速度仲裁状态所需的参数或表达式
    setTunnelLock(tunnel_lock);  // 调用setTunnelLock完成维护速度仲裁状态中的当前步骤

    // FOLDING/GATE/EXIT have no tracker commands, but the mux must keep
    // selecting the tunnel input. Publish a zero command on that topic at the
    // control rate instead of relying on the single stop message at the gate.
    if (state_ == State::kFolding || state_ == State::kGate || state_ == State::kExit) {  // 综合检查维护速度仲裁状态所依赖的条件
      stopRobot();  // 发布零速度，停止平移与旋转
    }  // 结束条件分支（维护速度仲裁状态）
    publishStatus();  // 向外部报告当前阶段、误差与进度
  }  // 结束tick函数

  void tickApproach(bool have_pose, const tnav::Pose2& pose) {  // 以实时位姿判断是否已到门线，单靠导航成功回调不能接管
    if (!have_pose) return;  // 核对门线位置和航向，满足条件则提前返回
    const double d = tnav::dist(pose.pos(), gate_);  // 核对门线位置和航向，设置d
    // Accept either the gate heading or the opposite one: in a tight exit
    // alcove the omni robot can keep its heading and drive backwards through
    // the bore instead of attempting an impossible U-turn.
    const double dyaw = std::abs(tnav::wrapToPi(pose.yaw - gate_yaw_));  // 核对门线位置和航向，取绝对值得到dyaw
    const double dyaw_rev = std::abs(tnav::wrapToPi(pose.yaw - (gate_yaw_ + tnav::kPi)));  // 核对门线位置和航向，取绝对值得到dyaw_rev
    const double yaw_err = std::min(dyaw, dyaw_rev);  // 正向和反向对齐均可，采用较小角差
    const bool at_gate = d < gate_tolerance_ && yaw_err < gate_yaw_tolerance_;  // 距离与角度都在容差内才允许接管
    if (at_gate) {  // 核对门线位置和航向，检查at_gate是否成立
      // Take the gate before folding: Nav2 must not keep driving while the
      // gimbal is folding and the tunnel planner is locking a trajectory.
      cancelNavGoal();  // 撤销仍在执行的接近段导航请求
      stopRobot();  // 发布零速度，停止平移与旋转
      beginFolding();  // 调用beginFolding完成处理接近动作结果中的当前步骤
      return;  // 结束本次调用（处理接近动作结果）
    }  // 结束条件分支（处理接近动作结果）
    if (nav_done_) {  // 处理接近动作结果，检查接近动作是否结束是否成立
      nav_done_ = false;  // 将接近动作是否结束置为假（处理接近动作结果）
      if (!nav_ok_) {  // 处理接近动作结果，条件成立时中止当前任务
        abort("Nav2 could not reach the tunnel gate");  // 中止当前穿洞动作并报告失败原因
        return;  // 结束本次调用（处理接近动作结果）
      }  // 结束条件分支（处理接近动作结果）
      // Nav2 reported success but the gate tolerances are tighter than the
      // Nav2 goal checker's. Send a fresh approach goal instead of waiting
      // forever at d < 3 m (the old code only retried when d > 3.0).
    }  // 结束条件分支（处理接近动作结果）
    // (Re)send the approach goal only when no goal is currently active or
    // pending. Sending every tick preempts the previous NavigateToPose, and its
    // preemption result looks like a navigation failure to the callback.
    if (!nav_goal_ready_ && !nav_goal_pending_ && use_nav2_for_approach_) {  // 综合检查处理接近动作结果所依赖的条件
      sendNavGoal(gate_, gate_yaw_);  // 通过兼容动作接口请求到达门线位姿
    }  // 结束条件分支（处理接近动作结果）
  }  // 结束tickApproach函数

  void beginFolding() {  // 定义函数，用于准备通行姿态
    const double want = fold_deg_[tunnel_->name];  // 准备通行姿态，设置want
    if (tunnel_->clearance > robot_height_) {  // 准备通行姿态，检查tunnel_->顶部净空（米）大于robot_height_是否成立
      RCLCPP_INFO(get_logger(), "clearance %.2f m > robot %.2f m: no fold needed", tunnel_->clearance, robot_height_);  // 输出诊断信息，记录准备通行姿态的情况
      fold_target_ = fold_state_;  // 准备通行姿态，设置fold_target_
    } else {  // 准备通行姿态，处理其余情况
      fold_target_ = want;  // 准备通行姿态，设置fold_target_
      std_msgs::msg::Float64 m;  // 声明m，用于准备通行姿态
      m.data = want;  // 准备通行姿态，设置m.data
      fold_pub_->publish(m);  // 发布当前消息，用于准备通行姿态
      RCLCPP_INFO(get_logger(), "folding gimbal to %.2f rad for a %.2f m bore", want, tunnel_->clearance);  // 输出诊断信息，记录准备通行姿态的情况
    }  // 结束准备通行姿态的当前作用域
    fold_started_ = now();  // 读取当前时刻，用于准备通行姿态
    setState(State::kFolding);  // 将穿洞状态切换到kFolding
  }  // 结束beginFolding函数

  void tickFolding() {  // 定义函数，用于等待姿态反馈
    const double dt = (now() - fold_started_).seconds();  // 等待姿态反馈，计算时间间隔
    if (dt < fold_settle_) return;  // never pass on the very first tick  // 等待姿态反馈，满足条件则提前返回
    const bool converged = std::abs(fold_state_ - fold_target_) < fold_tolerance_;  // 等待姿态反馈，取绝对值得到converged
    if (converged || dt > fold_timeout_) {  // 等待姿态反馈，检查converged 或 时间间隔大于fold_timeout_是否成立
      if (!converged) {  // 等待姿态反馈，检查converged是否为假
        if (!require_fold_feedback_) {  // 等待姿态反馈，检查require_fold_feedback_是否为假
          RCLCPP_WARN(get_logger(),  // 输出诊断信息，记录等待姿态反馈的情况
                      "no fold feedback after %.1f s: proceeding on the commanded angle %.2f "  // 提供等待姿态反馈所需的文本内容
                      "(require_fold_feedback:=false)",  // 提供等待姿态反馈所需的文本内容
                      dt, fold_target_);  // 补充等待姿态反馈所需的参数或表达式
        } else {  // 等待姿态反馈，处理其余情况
          // On hardware this is a hard safety interlock: without a converged
          // fold the robot is still 0.44 m tall and must not enter a 0.30 m
          // bore. Do not downgrade this to a warning.
          abort("fold did not converge in " + std::to_string(dt) + " s (commanded " +  // 中止当前穿洞动作并报告失败原因
                std::to_string(fold_target_) + ", measured " + std::to_string(fold_state_) +  // 调用标准库完成等待姿态反馈
                "); refusing to enter the bore");  // 提供等待姿态反馈所需的文本内容
          return;  // 结束本次调用（等待姿态反馈）
        }  // 结束等待姿态反馈的当前作用域
      }  // 结束条件分支（等待姿态反馈）
      RCLCPP_INFO(get_logger(), "fold settled at %.2f rad (target %.2f), checking the gate", fold_state_,  // 输出诊断信息，记录等待姿态反馈的情况
                  fold_target_);  // 补充等待姿态反馈所需的参数或表达式
      replan();  // 调用replan完成等待姿态反馈中的当前步骤
      setState(State::kGate);  // 将穿洞状态切换到kGate
    }  // 结束条件分支（等待姿态反馈）
  }  // 结束tickFolding函数

  void replan() {  // 定义函数，用于刷新候选轨迹
    RCLCPP_INFO(get_logger(), "plan start pose: (%.3f, %.3f, yaw %.3f), gate (%.3f, %.3f, yaw %.3f)",  // 输出诊断信息，记录刷新候选轨迹的情况
                pose_.x, pose_.y, pose_.yaw, gate_.x, gate_.y, gate_yaw_);  // 补充刷新候选轨迹所需的参数或表达式
    plan_ = planner_.planThroughTunnel(pose_, *tunnel_, reverse_, exit_lead_, v_exit_);  // 生成指定通道的路径和时序轨迹，用于刷新候选轨迹
    plan_time_ = now();  // 读取当前时刻，用于刷新候选轨迹
    if (!plan_.success) {  // 刷新候选轨迹，检查plan_.是否失败
      RCLCPP_WARN(get_logger(), "plan failed: %s", plan_.reason.c_str());  // 输出诊断信息，记录刷新候选轨迹的情况
    } else {  // 刷新候选轨迹，处理其余情况
      RCLCPP_INFO(get_logger(), "plan ok: %.2f m, %.2f s, %.1f ms, min clearance %.2f m", plan_.stats.traj_len,  // 输出诊断信息，记录刷新候选轨迹的情况
                  plan_.stats.duration, plan_.stats.solve_ms, plan_.stats.min_clearance);  // 补充刷新候选轨迹所需的参数或表达式
    }  // 结束刷新候选轨迹的当前作用域
  }  // 结束replan函数

  void tickGate(bool have_pose, const tnav::Pose2& pose) {  // 定义函数，用于复核门线和计划时效
    if (!have_pose) return;  // 本周期没有新位姿时暂缓门线判断
    // refresh the plan while we wait for the commit conditions
    if ((now() - plan_time_).seconds() > plan_refresh_) replan();  // 计划已超过刷新周期时从当前位姿重算
    if (!plan_.success) {  // 复核门线和计划时效，条件成立时中止当前任务
      abort("cannot plan through the bore: " + plan_.reason);  // 中止当前穿洞动作并报告失败原因
      return;  // 结束本次调用（复核门线和计划时效）
    }  // 结束条件分支（复核门线和计划时效）
    const double d = tnav::dist(pose.pos(), gate_);  // 计算车体中心距接管点的直线距离
    const double dyaw = std::abs(tnav::wrapToPi(pose.yaw - gate_yaw_));  // 测量车头与预定入口方向的最短角差
    const double dyaw_rev = std::abs(tnav::wrapToPi(pose.yaw - (gate_yaw_ + tnav::kPi)));  // 同时考虑车头朝反方向的情况
    const double yaw_err = std::min(dyaw, dyaw_rev);  // 按较接近的朝向检查停车姿态
    if (d > gate_tolerance_ * 2.0 || yaw_err > gate_yaw_tolerance_ * 2.0) {  // 超过两倍容差时重新请求接近门线
      RCLCPP_INFO(get_logger(), "gate pose lost (d=%.2f, dyaw=%.2f): back to approach", d, yaw_err);  // 输出诊断信息，记录复核门线和计划时效的情况
      setState(State::kApproach);  // 将穿洞状态切换到kApproach
      if (use_nav2_for_approach_) sendNavGoal(gate_, gate_yaw_);  // 仅在启用普通导航接近功能时重发目标
      return;  // 结束本次调用（复核门线和计划时效）
    }  // 结束条件分支（复核门线和计划时效）
    const double age = (now() - plan_time_).seconds();  // 求候选轨迹生成至今的秒数
    const double speed = std::hypot(body_vel_.vx, body_vel_.vy);  // 取里程计纵横速度合成的实际平移速率
    if (age < max_plan_age_ && speed < 1.2) {  // 计划仍有效且实测速率低于阈值时才锁定轨迹
      commit();  // 将当前候选计划移交给轨迹跟踪器
    }  // 结束条件分支（复核门线和计划时效）
  }  // 结束tickGate函数

  void commit() {  // 从此处开始按已选轨迹跟踪
    tracker_.configure(trackerParams());  // 将反馈增益和速度约束交给跟踪器
    tracker_.setTrajectory(tnav::Trajectory(plan_.traj));  // 装入已规划的轨迹并清除上一轮进度
    tracker_.reset(pose_);  // 将当前位姿投影到参考轨迹以初始化偏差
    committed_ = true;  // 将是否已锁定轨迹置为真（锁定轨迹并发布可视化）
    commit_time_ = now();  // 读取当前时刻，用于锁定轨迹并发布可视化
    traj_pub_->publish(pathMsg(plan_.traj, *tunnel_));  // 发布当前消息，用于锁定轨迹并发布可视化
    corridor_pub_->publish(corridorMarkers(plan_.corridor));  // 发布当前消息，用于锁定轨迹并发布可视化
    RCLCPP_INFO(get_logger(), "committed: %.2f m, %.2f s, lateral budget %.3f m", plan_.stats.traj_len,  // 输出诊断信息，记录锁定轨迹并发布可视化的情况
                plan_.stats.duration, plan_.stats.lateral_budget);  // 补充锁定轨迹并发布可视化所需的参数或表达式
    setState(State::kTransit);  // 将穿洞状态切换到kTransit
  }  // 结束commit函数

  tnav::TrackerParams trackerParams() const {  // 定义函数，用于组装跟踪参数
    tnav::TrackerParams t;  // 声明t，用于组装跟踪参数
    t.kp_lat = kp_lat_;  // 组装跟踪参数，设置横向比例增益
    t.kd_lat = kd_lat_;  // 组装跟踪参数，设置横向微分增益
    t.kp_long = kp_long_;  // 组装跟踪参数，设置纵向比例增益
    t.kp_yaw = kp_yaw_;  // 组装跟踪参数，设置航向比例增益
    t.max_lat_cmd = max_lat_cmd_;  // 组装跟踪参数，设置横向命令上限
    t.max_long_cmd = max_long_cmd_;  // 组装跟踪参数，设置纵向命令上限
    t.max_yaw_rate = max_yaw_rate_;  // 组装跟踪参数，设置角速度上限
    t.lat_abort = lateral_abort_;  // 组装跟踪参数，设置横偏中止阈值
    t.brake_decel = pp_.a_decel_max;  // 组装跟踪参数，设置制动减速度
    return t;  // 组装跟踪参数，返回t
  }  // 结束trackerParams函数

  void tickTransit(bool have_pose, const tnav::Pose2& pose) {  // 定义函数，用于执行一次轨迹跟踪
    if (!have_pose) {  // 执行一次轨迹跟踪，检查have_pose是否为假
      stopRobot();  // 发布零速度，停止平移与旋转
      abort("lost map->base while inside the bore");  // 中止当前穿洞动作并报告失败原因
      return;  // 结束本次调用（执行一次轨迹跟踪）
    }  // 结束条件分支（执行一次轨迹跟踪）
    const double dt = 1.0 / std::max(5.0, get_parameter("control_rate").as_double());  // 由配置频率估计周期，未测量实际回调间隔
    tracker_.setSpeedScale(speed_scale_);  // 将本次动作选定的速度系数交给跟踪器
    const tnav::Twist cmd = tracker_.update(pose, body_vel_, dt);  // 由当前位姿和周期计算跟踪速度，用于执行一次轨迹跟踪
    if (tracker_.aborted()) {  // 执行一次轨迹跟踪，检查tracker_.是否中止是否成立
      stopRobot();  // 发布零速度，停止平移与旋转
      abort("tracker abort: " + tracker_.abortReason());  // 中止当前穿洞动作并报告失败原因
      return;  // 结束本次调用（执行一次轨迹跟踪）
    }  // 结束条件分支（执行一次轨迹跟踪）
    publishCmd(cmd);  // 调用publishCmd完成执行一次轨迹跟踪中的当前步骤
    if (tracker_.finished()) {  // 执行一次轨迹跟踪，检查tracker_.是否完成是否成立
      stopRobot();  // 发布零速度，停止平移与旋转
      RCLCPP_INFO(get_logger(), "transit done: %.2f m in %.1f s", tracker_.progress(),  // 输出诊断信息，记录执行一次轨迹跟踪的情况
                  (now() - commit_time_).seconds());  // 补充执行一次轨迹跟踪所需的参数或表达式
      beginUnfold();  // 调用beginUnfold完成执行一次轨迹跟踪中的当前步骤
      return;  // 结束本次调用（执行一次轨迹跟踪）
    }  // 结束条件分支（执行一次轨迹跟踪）
    if (std::abs(tracker_.lateralError()) > lateral_abort_) {  // 综合检查执行一次轨迹跟踪所依赖的条件
      stopRobot();  // 发布零速度，停止平移与旋转
      abort("lateral error " + std::to_string(tracker_.lateralError()) + " m exceeded the budget");  // 中止当前穿洞动作并报告失败原因
    }  // 结束条件分支（执行一次轨迹跟踪）
  }  // 结束tickTransit函数

  void beginUnfold() {  // 定义函数，用于处理出口阶段
    std_msgs::msg::Float64 m;  // 声明m，用于处理出口阶段
    m.data = 0.0;  // 将data设为0.0，用于处理出口阶段
    fold_pub_->publish(m);  // 发布当前消息，用于处理出口阶段
    fold_started_ = now();  // 读取当前时刻，用于处理出口阶段
    setState(State::kExit);  // 将穿洞状态切换到kExit
  }  // 结束beginUnfold函数

  void tickExit() {  // 定义函数，用于处理出口阶段
    if ((now() - fold_started_).seconds() > fold_timeout_ || std::abs(fold_state_) < 0.05) {  // 综合检查处理出口阶段所依赖的条件
      if (goalHandle_ && goalHandle_->is_active()) {  // 处理出口阶段，检查goalHandle_ 且 goalHandle_->is_active是否成立
        auto res = std::make_shared<Traverse::Result>();  // 处理出口阶段，设置res
        res->success = true;  // 将是否成功置为真（处理出口阶段）
        res->message = "traversed '" + tunnel_->name + "'";  // 处理出口阶段，计算可读的状态或原因
        res->elapsed = static_cast<float>((now() - started_).seconds());  // 处理出口阶段，计算耗时（秒）
        res->distance = static_cast<float>(plan_.stats.traj_len);  // 处理出口阶段，设置距离（米）
        goalHandle_->succeed(res);  // 调用succeed完成处理出口阶段中的当前步骤
      }  // 结束条件分支（处理出口阶段）
      RCLCPP_INFO(get_logger(), "traversal of '%s' finished", tunnel_->name.c_str());  // 输出诊断信息，记录处理出口阶段的情况
      reset();  // 调用reset完成处理出口阶段中的当前步骤
    }  // 结束条件分支（处理出口阶段）
  }  // 结束tickExit函数

  void abort(const std::string& why) {  // 定义函数，用于中止并反馈原因
    RCLCPP_ERROR(get_logger(), "aborting: %s", why.c_str());  // 输出诊断信息，记录中止并反馈原因的情况
    cancelNavGoal();  // 撤销仍在执行的接近段导航请求
    stopRobot();  // 发布零速度，停止平移与旋转
    // Nav2 has been canceled, so releasing the mux lock is safe; the robot is
    // held by the zero on cmd_vel_tunnel and by Nav2's idle zero after the mux
    // falls back.
    setTunnelLock(false);  // 调用setTunnelLock完成中止并反馈原因中的当前步骤
    abort_reason_ = why;  // 中止并反馈原因，设置中止原因
    aborted_ = true;  // 将是否中止置为真（中止并反馈原因）
    if (goalHandle_ && goalHandle_->is_active()) {  // 中止并反馈原因，检查goalHandle_ 且 goalHandle_->is_active是否成立
      auto res = std::make_shared<Traverse::Result>();  // 中止并反馈原因，设置res
      res->success = false;  // 将是否成功置为假（中止并反馈原因）
      res->message = why;  // 中止并反馈原因，设置可读的状态或原因
      res->elapsed = static_cast<float>((now() - started_).seconds());  // 中止并反馈原因，计算耗时（秒）
      res->distance = static_cast<float>(tracker_.progress());  // 中止并反馈原因，设置距离（米）
      goalHandle_->abort(res);  // 调用abort完成中止并反馈原因中的当前步骤
    }  // 结束条件分支（中止并反馈原因）
    // a robot stopped inside a bore must not stay folded forever
    std_msgs::msg::Float64 m;  // 声明m，用于中止并反馈原因
    m.data = 0.0;  // 将data设为0.0，用于中止并反馈原因
    fold_pub_->publish(m);  // 发布当前消息，用于中止并反馈原因
    // Release the "one traversal at a time" latch, otherwise every later goal
    // is rejected forever after a single abort. Keep state_ = ABORTED so the
    // status topic still reports what happened; startTraverse() clears it next.
    active_ = false;  // 将是否有正在执行的任务置为假（中止并反馈原因）
    committed_ = false;  // 将是否已锁定轨迹置为假（中止并反馈原因）
    goalHandle_.reset();  // 调用goalHandle_.reset完成中止并反馈原因中的当前步骤
    setState(State::kAborted);  // 将穿洞状态切换到kAborted
  }  // 结束abort函数

  void reset() {  // 定义函数，用于复位任务
    cancelNavGoal();  // 撤销仍在执行的接近段导航请求
    active_ = false;  // 将是否有正在执行的任务置为假（复位任务）
    committed_ = false;  // 将是否已锁定轨迹置为假（复位任务）
    tunnel_ = nullptr;  // 将tunnel设为nullptr，用于复位任务
    goalHandle_.reset();  // 调用goalHandle_.reset完成复位任务中的当前步骤
    stopRobot();  // 发布零速度，停止平移与旋转
    setTunnelLock(false);  // 调用setTunnelLock完成复位任务中的当前步骤
    setState(State::kIdle);  // 将穿洞状态切换到kIdle
  }  // 结束reset函数

  // ------------------------------------------------------------- outputs
  void publishCmd(const tnav::Twist& t) {  // 定义函数，用于封装车体速度
    geometry_msgs::msg::Twist m;  // 声明m，用于封装车体速度
    m.linear.x = t.vx;  // 封装车体速度，设置m.linear.x
    m.linear.y = t.vy;  // 封装车体速度，设置m.linear.y
    m.angular.z = t.wz;  // 封装车体速度，设置m.angular.z
    cmd_pub_->publish(m);  // 发布当前消息，用于封装车体速度
  }  // 结束publishCmd函数

  void stopRobot() {  // 定义函数，用于发出零速度
    geometry_msgs::msg::Twist m;  // 声明m，用于发出零速度
    cmd_pub_->publish(m);  // 发布当前消息，用于发出零速度
  }  // 结束stopRobot函数

  void publishStatus() {  // 定义函数，用于发布进度与动作反馈
    tunnel_nav_msgs::msg::TunnelStatus s;  // 声明s，用于发布进度与动作反馈
    s.tunnel_id = tunnel_ ? tunnel_->name : "";  // 发布进度与动作反馈，根据条件选取隧道标识
    s.state = stateName(state_);  // 发布进度与动作反馈，设置所处阶段
    s.committed = committed_;  // 发布进度与动作反馈，设置是否已锁定轨迹
    s.plan_ms = static_cast<float>(plan_.stats.solve_ms);  // 发布进度与动作反馈，设置最近规划耗时（毫秒）
    s.min_clearance = static_cast<float>(plan_.stats.min_clearance);  // 发布进度与动作反馈，设置最小间隙（米）
    if (committed_) {  // 发布进度与动作反馈，检查是否已锁定轨迹是否成立
      s.progress = static_cast<float>(tracker_.progress() / std::max(1e-6, tracker_.trajectory().length()));  // 将以米计的已走弧长换算成归一化进度
      s.remaining = static_cast<float>(tracker_.remaining());  // 发布进度与动作反馈，设置剩余路程（米）
      s.lateral_error = static_cast<float>(tracker_.lateralError());  // 发布进度与动作反馈，设置有符号横向偏差（米）
      s.heading_error = static_cast<float>(tracker_.headingError());  // 发布进度与动作反馈，设置航向偏差（弧度）
      s.speed = static_cast<float>(tracker_.referenceSpeed());  // 发布进度与动作反馈，设置参考速度（米每秒）
    }  // 结束条件分支（发布进度与动作反馈）
    s.message = aborted_ ? abort_reason_ : (plan_.success ? "" : plan_.reason);  // 发布进度与动作反馈，根据条件选取可读的状态或原因
    status_pub_->publish(s);  // 发布当前消息，用于发布进度与动作反馈

    if (state_ == State::kTransit && goalHandle_ && goalHandle_->is_active()) {  // 综合检查发布进度与动作反馈所依赖的条件
      auto fb = std::make_shared<Traverse::Feedback>();  // 发布进度与动作反馈，设置fb
      fb->state = s.state;  // 发布进度与动作反馈，设置所处阶段
      fb->progress = s.progress;  // 发布进度与动作反馈，设置进度
      fb->remaining = s.remaining;  // 发布进度与动作反馈，设置剩余路程（米）
      fb->lateral_error = s.lateral_error;  // 发布进度与动作反馈，设置有符号横向偏差（米）
      fb->heading_error = s.heading_error;  // 发布进度与动作反馈，设置航向偏差（弧度）
      fb->speed = s.speed;  // 发布进度与动作反馈，设置参考速度（米每秒）
      goalHandle_->publish_feedback(fb);  // 调用publish_feedback完成发布进度与动作反馈中的当前步骤
    }  // 结束条件分支（发布进度与动作反馈）
  }  // 结束publishStatus函数

  nav_msgs::msg::Path pathMsg(const std::vector<tnav::TrajectoryPoint>& traj, const tnav::TunnelSpec& t) {  // 定义函数，用于将轨迹转为ROS路径
    nav_msgs::msg::Path path;  // 声明路径，用于将轨迹转为ROS路径
    path.header.frame_id = map_frame_;  // 将轨迹转为ROS路径，设置参考坐标系
    path.header.stamp = now();  // 读取当前时刻，用于将轨迹转为ROS路径
    for (const auto& p : traj) {  // 逐个读取traj中的元素以将轨迹转为ROS路径
      geometry_msgs::msg::PoseStamped ps;  // 声明ps，用于将轨迹转为ROS路径
      ps.header = path.header;  // 将轨迹转为ROS路径，设置ps.header
      ps.pose.position.x = p.x;  // 将轨迹转为ROS路径，设置ps.pose.position.x
      ps.pose.position.y = p.y;  // 将轨迹转为ROS路径，设置ps.pose.position.y
      ps.pose.orientation = toQuat(p.yaw);  // 将轨迹转为ROS路径，设置ps.pose.orientation
      path.poses.push_back(ps);  // 向序列末尾追加元素，用于将轨迹转为ROS路径
    }  // 结束遍历（将轨迹转为ROS路径）
    (void)t;  // 补充将轨迹转为ROS路径所需的参数或表达式
    return path;  // 将轨迹转为ROS路径，返回路径
  }  // 结束pathMsg函数

  visualization_msgs::msg::MarkerArray corridorMarkers(const std::vector<tnav::Box2>& boxes) {  // 定义函数，用于绘制走廊矩形
    visualization_msgs::msg::MarkerArray arr;  // 声明arr，用于绘制走廊矩形
    for (size_t i = 0; i < boxes.size(); ++i) {  // 绘制走廊矩形，逐项遍历并更新i
      visualization_msgs::msg::Marker m;  // 声明m，用于绘制走廊矩形
      m.header.frame_id = map_frame_;  // 绘制走廊矩形，设置参考坐标系
      m.header.stamp = now();  // 读取当前时刻，用于绘制走廊矩形
      m.ns = "corridor";  // 绘制走廊矩形，设置m.ns
      m.id = static_cast<int>(i);  // 绘制走廊矩形，设置隧道标识
      m.type = visualization_msgs::msg::Marker::CUBE;  // 绘制走廊矩形，设置m.type
      m.action = visualization_msgs::msg::Marker::ADD;  // 绘制走廊矩形，设置m.action
      m.pose.position.x = boxes[i].c.x;  // 绘制走廊矩形，设置m.pose.position.x
      m.pose.position.y = boxes[i].c.y;  // 绘制走廊矩形，设置m.pose.position.y
      m.pose.position.z = 0.05;  // 绘制走廊矩形，设置m.pose.position.z
      m.pose.orientation = toQuat(boxes[i].theta);  // 绘制走廊矩形，设置m.pose.orientation
      m.scale.x = 2.0 * boxes[i].hw;  // 绘制走廊矩形，计算m.scale.x
      m.scale.y = 2.0 * boxes[i].hh;  // 绘制走廊矩形，计算m.scale.y
      m.scale.z = 0.10;  // 绘制走廊矩形，设置m.scale.z
      m.color.r = 0.1f;  // 绘制走廊矩形，设置m.color.r
      m.color.g = 0.9f;  // 绘制走廊矩形，设置m.color.g
      m.color.b = 0.3f;  // 绘制走廊矩形，设置m.color.b
      m.color.a = 0.25f;  // 绘制走廊矩形，设置m.color.a
      arr.markers.push_back(m);  // 向序列末尾追加元素，用于绘制走廊矩形
    }  // 结束遍历（绘制走廊矩形）
    return arr;  // 绘制走廊矩形，返回arr
  }  // 结束corridorMarkers函数

  void setState(State s) {  // 定义函数，用于记录状态切换
    if (state_ != s) RCLCPP_INFO(get_logger(), "state %s -> %s", stateName(state_), stateName(s));  // 记录状态切换，判断是否进入该分支
    state_ = s;  // 记录状态切换，设置所处阶段
  }  // 结束setState函数

  // ------------------------------------------------------------- members
  std::shared_ptr<tnav::OccupancyGrid> grid_;  // 声明占据栅格，用于记录状态切换
  tnav::PlannerParams pp_;  // 声明pp_，用于保存节点运行状态
  tnav::TunnelPlanner planner_;  // 声明planner_，用于保存节点运行状态
  tnav::TunnelTracker tracker_;  // 声明tracker_，用于保存节点运行状态
  std::vector<tnav::TunnelSpec> tunnels_;  // 声明tunnels_，用于保存节点运行状态
  std::map<std::string, double> fold_deg_;  // 声明fold_deg_，用于保存节点运行状态

  std::unique_ptr<tf2_ros::Buffer> tf_buffer_;  // 声明tf_buffer_，用于保存节点运行状态
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;  // 声明tf_listener_，用于保存节点运行状态
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_pub_;  // 声明cmd_pub_，用于保存节点运行状态
  rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr fold_pub_;  // 声明fold_pub_，用于保存节点运行状态
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr lock_pub_;  // 声明lock_pub_，用于保存节点运行状态
  rclcpp::Publisher<tunnel_nav_msgs::msg::TunnelStatus>::SharedPtr status_pub_;  // 声明status_pub_，用于保存节点运行状态
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr traj_pub_;  // 声明traj_pub_，用于保存节点运行状态
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr corridor_pub_;  // 声明corridor_pub_，用于保存节点运行状态
  rclcpp::Subscription<std_msgs::msg::Float64>::SharedPtr fold_sub_;  // 声明fold_sub_，用于保存节点运行状态
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;  // 声明odom_sub_，用于保存节点运行状态
  rclcpp::Service<tunnel_nav_msgs::srv::PlanTunnel>::SharedPtr service_;  // 声明service_，用于保存节点运行状态
  rclcpp_action::Server<Traverse>::SharedPtr action_server_;  // 声明action_server_，用于保存节点运行状态
  rclcpp_action::Client<NavigateToPose>::SharedPtr nav2_client_;  // 声明nav2_client_，用于保存节点运行状态
  rclcpp::TimerBase::SharedPtr timer_;  // 声明timer_，用于保存节点运行状态

  std::string map_frame_{"map"};  // 声明地图坐标系，用于保存节点运行状态
  std::string base_frame_{"chassis"};  // 声明车体坐标系，用于保存节点运行状态
  std::string fold_topic_;  // 声明fold_topic_，用于保存节点运行状态
  std::string fold_state_topic_;  // 声明fold_state_topic_，用于保存节点运行状态
  std::string lock_topic_;  // 声明lock_topic_，用于保存节点运行状态
  double gate_tolerance_{0.30};  // 声明接管距离容差，用于保存节点运行状态
  double gate_yaw_tolerance_{0.25};  // 声明接管角度容差，用于保存节点运行状态
  double fold_timeout_{3.0};  // 声明fold_timeout_，用于保存节点运行状态
  double exit_lead_{3.0};  // 声明出口外延距离（米），用于保存节点运行状态
  double v_exit_{1.2};  // 声明期望出口速度，用于保存节点运行状态
  double lateral_abort_{0.13};  // 声明lateral_abort_，用于保存节点运行状态
  double plan_refresh_{0.5};  // 声明plan_refresh_，用于保存节点运行状态
  double max_plan_age_{0.6};  // 声明max_plan_age_，用于保存节点运行状态
  double robot_height_{0.441};  // 声明robot_height_，用于保存节点运行状态
  double kp_lat_{6.0};  // 声明横向比例增益，用于保存节点运行状态
  double kd_lat_{2.0};  // 声明横向微分增益，用于保存节点运行状态
  double kp_long_{2.0};  // 声明纵向比例增益，用于保存节点运行状态
  double kp_yaw_{2.0};  // 声明航向比例增益，用于保存节点运行状态
  double max_lat_cmd_{1.2};  // 声明横向命令上限，用于保存节点运行状态
  double max_long_cmd_{2.8};  // 声明纵向命令上限，用于保存节点运行状态
  double max_yaw_rate_{3.0};  // 声明角速度上限，用于保存节点运行状态
  bool use_nav2_for_approach_{true};  // 声明use_nav2_for_approach_，用于保存节点运行状态

  State state_{State::kIdle};  // 声明所处阶段，用于保存节点运行状态
  const tnav::TunnelSpec* tunnel_{nullptr};  // 声明tunnel_，用于保存节点运行状态
  bool reverse_{false};  // 声明是否交换两端通行方向，用于保存节点运行状态
  double speed_scale_{1.0};  // 声明参考速度比例，用于保存节点运行状态
  bool active_{false};  // 声明是否有正在执行的任务，用于保存节点运行状态
  bool committed_{false};  // 声明是否已锁定轨迹，用于保存节点运行状态
  bool aborted_{false};  // 声明是否中止，用于保存节点运行状态
  std::string abort_reason_;  // 声明中止原因，用于保存节点运行状态
  tnav::Vec2 gate_;  // 声明接管点，用于保存节点运行状态
  double gate_yaw_{0.0};  // 声明接管航向，用于保存节点运行状态
  tnav::Pose2 pose_;  // 声明pose_，用于保存节点运行状态
  tnav::Twist body_vel_;  // 声明body_vel_，用于保存节点运行状态
  rclcpp::Time odom_stamp_;  // 声明odom_stamp_，用于保存节点运行状态
  tnav::PlanResult plan_;  // 声明plan_，用于保存节点运行状态
  rclcpp::Time plan_time_;  // 声明最近规划时刻，用于保存节点运行状态
  rclcpp::Time started_;  // 声明started_，用于保存节点运行状态
  rclcpp::Time commit_time_;  // 声明锁定时刻，用于保存节点运行状态
  rclcpp::Time fold_started_;  // 声明fold_started_，用于保存节点运行状态
  double fold_tolerance_{0.05};  // 声明fold_tolerance_，用于保存节点运行状态
  double fold_settle_{0.20};  // 声明fold_settle_，用于保存节点运行状态
  bool require_fold_feedback_{true};  // 声明require_fold_feedback_，用于保存节点运行状态
  double fold_state_{0.0};  // 声明fold_state_，用于保存节点运行状态
  double fold_target_{0.0};  // 声明fold_target_，用于保存节点运行状态
  bool nav_done_{false};  // 声明接近动作是否结束，用于保存节点运行状态
  bool nav_ok_{false};  // 声明接近动作是否成功，用于保存节点运行状态
  std::uint64_t nav_goal_generation_{0};  // 声明nav_goal_generation_，用于保存节点运行状态
  bool nav_goal_ready_{false};  // 声明接近目标是否就绪，用于保存节点运行状态
  bool nav_goal_pending_{false};  // 声明是否等待目标应答，用于保存节点运行状态
  rclcpp_action::ClientGoalHandle<NavigateToPose>::SharedPtr nav_goal_handle_;  // 声明nav_goal_handle_，用于保存节点运行状态
  std::shared_ptr<GoalHandle> goalHandle_;  // 声明goalHandle_，用于保存节点运行状态
};  // 结束类定义（保存节点运行状态）

int main(int argc, char** argv) {  // 定义函数，用于启动双线程执行器
  rclcpp::init(argc, argv);  // 调用rclcpp::init完成启动双线程执行器中的当前步骤
  auto node = std::make_shared<TunnelNavNode>();  // 启动双线程执行器，设置node
  rclcpp::executors::MultiThreadedExecutor exec(rclcpp::ExecutorOptions(), 2);  // 声明exec，用于启动双线程执行器
  exec.add_node(node);  // 调用exec.add_node完成启动双线程执行器中的当前步骤
  exec.spin();  // 调用exec.spin完成启动双线程执行器中的当前步骤
  rclcpp::shutdown();  // 调用rclcpp::shutdown完成启动双线程执行器中的当前步骤
  return 0;  // 启动双线程执行器，返回0
}  // 结束main函数
