// Copyright 2026 tunnel_nav authors. Apache-2.0.
#include <algorithm>  // 引入algorithm的声明
#include <cmath>  // 引入cmath的声明

#include "easynav_common/RTTFBuffer.hpp"  // 引入RTTFBuffer的声明
#include "easynav_costmap_common/cost_values.hpp"  // 引入cost_values的声明
#include "easynav_costmap_planner/CostmapPlanner.hpp"  // 引入CostmapPlanner的声明
#include "nav_msgs/msg/goals.hpp"  // 引入goals的声明
#include "nav_msgs/msg/odometry.hpp"  // 引入odometry的声明
#include "pluginlib/class_list_macros.hpp"  // 引入class_list_macros的声明

namespace easynav  // 限定符号作用域
{  // 开始直连规划

namespace  // 限制辅助实现仅在当前编译单元可见
{  // 开始直连规划
bool clearSegment(  // 定义函数，用于检查线段端点
  const Costmap2D & map,  // 指定检查线段端点所用的数据类型和参数
  const geometry_msgs::msg::Point & from, const geometry_msgs::msg::Point & to)  // 指定检查线段端点所用的数据类型和参数
{  // 开始检查线段端点
  unsigned prev_x, prev_y, end_x, end_y;  // 声明end_y，用于检查线段端点
  if (!map.worldToMap(from.x, from.y, prev_x, prev_y) ||  // 检查map.worldToMap是否返回否，决定如何继续检查线段端点
    !map.worldToMap(to.x, to.y, end_x, end_y) ||  // 合并检查线段端点的判定条件
    map.getCost(prev_x, prev_y) != FREE_SPACE || map.getCost(end_x, end_y) != FREE_SPACE)  // 调用map.getCost完成检查线段端点中的当前步骤
  {  // 开始检查线段端点
    return false;  // 检查线段端点，返回否
  }  // 结束检查线段端点的当前作用域

  // Only shortcut through uninflated space. Adjacent samples are less than
  // one cell apart. At a diagonal transition check both side cells as well.
  const double dx = to.x - from.x;  // 以半格为步长采样，计算横坐标差
  const double dy = to.y - from.y;  // 以半格为步长采样，计算纵坐标差
  const auto steps = std::max(1u, static_cast<unsigned>(  // 至少采样一次，防止零长度线段造成除零
    std::ceil(std::hypot(dx, dy) / (map.getResolution() * 0.5))));  // 按半格分辨率向上取整得到采样段数
  for (unsigned i = 1; i <= steps; ++i) {  // 以半格为步长采样，逐项遍历并更新i
    const double u = static_cast<double>(i) / steps;  // 把采样序号换算为线段上的比例
    unsigned x, y;  // 保存当前采样栅格的列和行
    if (!map.worldToMap(from.x + u * dx, from.y + u * dy, x, y) ||  // 沿线段插值并将采样点转换为栅格，越界则拒绝直连
      map.getCost(x, y) != FREE_SPACE ||  // 直连只接受零代价格，膨胀代价也会影响选择
      (x != prev_x && y != prev_y &&  // 行和列同时变化表示本步沿对角线移动
      (map.getCost(x, prev_y) != FREE_SPACE || map.getCost(prev_x, y) != FREE_SPACE)))  // 检查斜对角两侧的相邻格，避免擦过障碍角
    {  // 开始检查斜穿拐角的邻格
      return false;  // 检查斜穿拐角的邻格，返回否
    }  // 结束检查斜穿拐角的邻格的当前作用域
    prev_x = x;  // 检查斜穿拐角的邻格，设置上一格列号
    prev_y = y;  // 检查斜穿拐角的邻格，设置上一格行号
  }  // 结束遍历（检查斜穿拐角的邻格）
  return true;  // 检查斜穿拐角的邻格，返回是
}  // 结束检查斜穿拐角的邻格的当前作用域
}  // namespace  // 结束命名空间

class StraightCostmapPlanner : public CostmapPlanner  // 扩展EasyNav原有规划器，增加直线路径优先的策略
{  // 开始验证规划输入
public:  // 以下接口对调用者开放
  void update(NavState & state) override  // 定义函数，用于验证规划输入
  {  // 开始验证规划输入
    if (!continuous_replan_ ||  // 验证规划输入，检查continuous_replan_ 或是否为假
      !state.has("goals") || !state.has("robot_pose") || !state.has("map"))  // 合并验证规划输入的判定条件
    {  // 开始验证规划输入
      fallback(state);  // 交回常规代价地图规划器处理
      return;  // 结束本次调用（验证规划输入）
    }  // 结束验证规划输入的当前作用域
    const auto & goals = state.get<nav_msgs::msg::Goals>("goals");  // 验证规划输入，设置goals
    if (goals.goals.empty() ||  // 验证规划输入，判断容器是否为空
      goals.header.frame_id != RTTFBuffer::getInstance()->get_tf_info().map_frame)  // 补充验证规划输入所需的参数或表达式
    {  // 开始验证规划输入
      fallback(state);  // 交回常规代价地图规划器处理
      return;  // 结束本次调用（验证规划输入）
    }  // 结束读取目标和当前位置的当前作用域
    const auto & odom = state.get_safe<nav_msgs::msg::Odometry>("robot_pose");  // 读取共享状态的线程安全副本，用于读取目标和当前位置
    const auto & map = state.get<Costmap2D>("map");  // 读取目标和当前位置，设置map
    const auto & goal = goals.goals.front().pose;  // 读取目标和当前位置，设置目标
    const auto & robot = odom.pose.pose.position;  // 读取目标和当前位置，设置车体位姿
    if (!std::isfinite(std::hypot(goal.position.x - robot.x, goal.position.y - robot.y))) {  // 读取目标和当前位置，检查数值是否有限
      following_line_ = false;  // 将following_line_置为假（读取目标和当前位置）
      clear_current_path(state);  // 调用clear_current_path完成读取目标和当前位置中的当前步骤
      return;  // 结束本次调用（读取目标和当前位置）
    }  // 结束条件分支（读取目标和当前位置）

    auto start = robot;  // 尝试复用原直线，设置起点
    if (following_line_ && current_goal_ == goal) {  // 尝试复用原直线，检查following_line_ 且 current_goal_等于目标是否成立
      // Keep the line fixed between replans so tracking errors cannot move it.
      // Recheck the remaining segment and the short lateral return to it.
      const auto & old_start = current_path_.poses.front().pose.position;  // 尝试复用原直线，设置old_start
      const double dx = goal.position.x - old_start.x;  // 尝试复用原直线，计算横坐标差
      const double dy = goal.position.y - old_start.y;  // 尝试复用原直线，计算纵坐标差
      const double length_squared = dx * dx + dy * dy;  // 尝试复用原直线，计算length_squared
      if (length_squared > 1e-9) {  // 求当前位置在线段上的垂足，检查length_squared大于1e-9是否成立
        const double u = std::clamp(  // 求当前位置在线段上的垂足，设置u
          ((robot.x - old_start.x) * dx + (robot.y - old_start.y) * dy) / length_squared,  // 用点积除以线段长度平方得到投影比例
          0.0, 1.0);  // 补充求当前位置在线段上的垂足所需的参数或表达式
        auto foot = old_start;  // 求当前位置在线段上的垂足，设置foot
        foot.x += u * dx;  // 求当前位置在线段上的垂足，累加foot.x
        foot.y += u * dy;  // 求当前位置在线段上的垂足，累加foot.y
        if (std::hypot(foot.x - robot.x, foot.y - robot.y) <= 0.30 &&  // 综合检查求当前位置在线段上的垂足所依赖的条件
          clearSegment(map, robot, foot) && clearSegment(map, foot, goal.position))  // 调用clearSegment完成求当前位置在线段上的垂足中的当前步骤
        {  // 开始求当前位置在线段上的垂足
          start = old_start;  // 求当前位置在线段上的垂足，设置起点
        }  // 结束求当前位置在线段上的垂足的当前作用域
      }  // 结束条件分支（求当前位置在线段上的垂足）
    }  // 结束条件分支（求当前位置在线段上的垂足）
    if (start == robot && !clearSegment(map, start, goal.position)) {  // 检查新的直达路线，直连条件不满足时交回基类规划
      fallback(state);  // 交回常规代价地图规划器处理
      return;  // 结束本次调用（检查新的直达路线）
    }  // 结束条件分支（检查新的直达路线）

    following_line_ = true;  // 将following_line_置为真（离散化直线路径）
    current_goal_ = goal;  // 离散化直线路径，设置current_goal_
    current_path_.header.frame_id = goals.header.frame_id;  // 离散化直线路径，设置参考坐标系
    current_path_.header.stamp = get_node()->now();  // 读取当前时刻，用于离散化直线路径
    const double dx = goal.position.x - start.x;  // 离散化直线路径，计算横坐标差
    const double dy = goal.position.y - start.y;  // 离散化直线路径，计算纵坐标差
    const auto segments = std::max(1u, static_cast<unsigned>(std::ceil(std::hypot(dx, dy) / 0.10)));  // 离散化直线路径，取较大值得到segments
    current_path_.poses.resize(segments + 1);  // 调整容器元素个数，用于离散化直线路径
    for (unsigned i = 0; i <= segments; ++i) {  // 离散化直线路径，逐项遍历并更新i
      const double u = static_cast<double>(i) / segments;  // 离散化直线路径，计算u
      auto & pose = current_path_.poses[i];  // 离散化直线路径，设置pose
      pose.header = current_path_.header;  // 离散化直线路径，设置pose.header
      pose.pose = goal;  // 离散化直线路径，设置pose.pose
      pose.pose.position.x = start.x + u * dx;  // 离散化直线路径，计算pose.pose.position.x
      pose.pose.position.y = start.y + u * dy;  // 离散化直线路径，计算pose.pose.position.y
    }  // 结束遍历（离散化直线路径）
    current_path_.poses.back().pose = goal;  // 离散化直线路径，设置.pose
    if (path_pub_->get_subscription_count() > 0) {  // 综合检查发布并共享路径所依赖的条件
      path_pub_->publish(current_path_);  // 发布当前消息，用于发布并共享路径
    }  // 结束条件分支（发布并共享路径）
    state.set("path", current_path_);  // 调用state.set完成发布并共享路径中的当前步骤
  }  // 结束发布并共享路径的当前作用域

private:  // 以下细节仅在类内部访问
  void fallback(NavState & state)  // 定义函数，用于发布并共享路径
  {  // 开始切回基类规划
    following_line_ = false;  // 退出直连模式，下一周期重新判断
    CostmapPlanner::update(state);  // 调用EasyNav基类的代价地图规划实现
  }  // 结束切回基类规划的当前作用域

  bool following_line_{false};  // 声明following_line_，用于切回基类规划
};  // 结束切回基类规划的当前作用域

}  // namespace easynav  // 结束命名空间

PLUGINLIB_EXPORT_CLASS(easynav::StraightCostmapPlanner, easynav::PlannerMethodBase)  // 向pluginlib注册实现，供配置文件按类名加载
