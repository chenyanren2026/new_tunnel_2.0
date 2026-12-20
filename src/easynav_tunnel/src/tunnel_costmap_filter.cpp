// Copyright 2026 tunnel_nav authors. Apache-2.0.
//
// See tunnel_costmap_filter.hpp for why a bore needs repainting at all.
#include "easynav_tunnel/tunnel_costmap_filter.hpp"  // 引入tunnel_costmap_filter的声明

#include <algorithm>  // 引入algorithm的声明
#include <cmath>  // 引入cmath的声明
#include <string>  // 引入string的声明
#include <vector>  // 引入vector的声明

#include <ament_index_cpp/get_package_share_directory.hpp>  // 引入get_package_share_directory的声明

#include "easynav_common/Parameters.hpp"  // 引入Parameters的声明
#include "rclcpp/rclcpp.hpp"  // 引入rclcpp的声明

namespace easynav  // 限定符号作用域
{  // 开始加载代价地图插件

TunnelCostmapFilter::TunnelCostmapFilter() = default;  // 调用TunnelCostmapFilter::TunnelCostmapFilter完成加载代价地图插件中的当前步骤
TunnelCostmapFilter::~TunnelCostmapFilter() = default;  // 补充加载代价地图插件所需的参数或表达式

void  // 补充加载代价地图插件所需的参数或表达式
TunnelCostmapFilter::on_initialize()  // 定义函数，用于读取重绘参数
{  // 开始读取重绘参数
  auto node = get_node();  // 读取重绘参数，设置node
  const auto & plugin_name = get_plugin_name();  // 读取重绘参数，设置plugin_name

  auto declare_and_get = [&node, &plugin_name](const std::string & name, auto & value) {  // 声明并配置读取重绘参数所需参数
      easynav::declare_parameter_if_absent(*node, plugin_name + "." + name, value);  // 声明并配置.
      node->get_parameter(plugin_name + "." + name, value);  // 读取运行参数，用于读取重绘参数
    };  // 结束读取重绘参数的当前作用域

  // The same file the TDT node reads: one source of truth for bore geometry.
  declare_and_get("package", package_);  // 声明并配置package
  declare_and_get("tunnels_file", tunnels_file_);  // 声明并配置tunnels_file
  declare_and_get("enabled", enabled_);  // 声明并配置enabled
  declare_and_get("paint.width_scale", width_scale_);  // 声明并配置paint.width_scale
  declare_and_get("paint.margin", margin_);  // 声明并配置paint.margin
  declare_and_get("paint.lead_in", lead_in_);  // 声明并配置paint.lead_in
  declare_and_get("paint.lead_out", lead_out_);  // 声明并配置paint.lead_out
  declare_and_get("paint.axis_band", axis_band_);  // 声明并配置paint.axis_band
  declare_and_get("cost.axis", cost_axis_);  // 声明并配置cost.axis
  declare_and_get("cost.edge", cost_edge_);  // 声明并配置cost.edge
  declare_and_get("clear_obstacles", clear_obstacles_);  // 声明并配置是否允许覆盖高代价格

  declare_and_get("block_covered_bores", block_covered_bores_);  // 声明并配置是否封闭有顶通道

  cost_axis_ = std::clamp<int64_t>(cost_axis_, 0, static_cast<int64_t>(MAX_NON_OBSTACLE));  // 读取重绘参数，设置cost_axis_
  cost_edge_ = std::clamp<int64_t>(cost_edge_, 0, static_cast<int64_t>(MAX_NON_OBSTACLE));  // 读取重绘参数，设置cost_edge_

  if (!enabled_) {  // 读取重绘参数，检查enabled_是否为假
    RCLCPP_WARN(  // 输出诊断信息，记录读取重绘参数的情况
      node->get_logger(), "[%s] disabled by parameter: bores stay blocked",  // 调用get_logger完成读取重绘参数中的当前步骤
      plugin_name.c_str());  // 调用plugin_name.c_str完成读取重绘参数中的当前步骤
    return;  // 结束本次调用（读取重绘参数）
  }  // 结束条件分支（读取重绘参数）

  const std::string resolved = resolveTunnelsFile();  // 读取重绘参数，设置resolved
  const auto loaded = easynav_tunnel::loadBores(resolved);  // 读取重绘参数，设置loaded
  if (!loaded.ok) {  // 读取重绘参数，检查loaded.ok是否为假
    // Loud, but not fatal: the robot can still navigate around the field without
    // bores, it just cannot plan into one.  Say so and carry on.
    RCLCPP_ERROR(  // 输出诊断信息，记录读取重绘参数的情况
      node->get_logger(),  // 调用get_logger完成读取重绘参数中的当前步骤
      "[%s] cannot load '%s' (%s): bores will NOT be repainted, plans will avoid them",  // 提供读取重绘参数所需的文本内容
      plugin_name.c_str(), resolved.c_str(), loaded.error.c_str());  // 调用plugin_name.c_str完成读取重绘参数中的当前步骤
    enabled_ = false;  // 将enabled_置为假（读取重绘参数）
    return;  // 结束本次调用（读取重绘参数）
  }  // 结束条件分支（读取重绘参数）

  bores_ = loaded.bores;  // 读取重绘参数，设置通道列表
  for (const auto & bore : bores_) {  // 逐个读取bores_中的元素以读取重绘参数
    RCLCPP_INFO(  // 输出诊断信息，记录读取重绘参数的情况
      node->get_logger(),  // 调用get_logger完成读取重绘参数中的当前步骤
      "[%s] bore '%s' (%.2f, %.2f) -> (%.2f, %.2f) width %.2f m clearance %.2f m%s",  // 提供读取重绘参数所需的文本内容
      plugin_name.c_str(), bore.name.c_str(), bore.x0, bore.y0, bore.x1, bore.y1,  // 调用plugin_name.c_str完成读取重绘参数中的当前步骤
      bore.width, bore.clearance, bore.openSky() ? " (open sky)" : "");  // 补充读取重绘参数所需的参数或表达式
  }  // 结束遍历（读取重绘参数）
  RCLCPP_INFO(  // 输出诊断信息，记录读取重绘参数的情况
    node->get_logger(),  // 调用get_logger完成读取重绘参数中的当前步骤
    "[%s] %zu bore(s) loaded from %s; axis cost %ld, wall cost %ld",  // 提供读取重绘参数所需的文本内容
    plugin_name.c_str(), bores_.size(), resolved.c_str(),  // 调用plugin_name.c_str完成读取重绘参数中的当前步骤
    static_cast<long>(cost_axis_), static_cast<long>(cost_edge_));  // 补充读取重绘参数所需的参数或表达式
}  // 结束读取重绘参数的当前作用域

std::string  // 补充读取重绘参数所需的参数或表达式
TunnelCostmapFilter::resolveTunnelsFile()  // 定义函数，用于解析隧道表路径
{  // 开始解析隧道表路径
  if (tunnels_file_.empty()) {  // 解析隧道表路径，判断容器是否为空
    return tunnels_file_;  // 解析隧道表路径，返回tunnels_file_
  }  // 结束条件分支（解析隧道表路径）
  const bool absolute =  // 解析隧道表路径，设置absolute
    tunnels_file_[0] == '/' || (tunnels_file_.size() > 2 && tunnels_file_[1] == ':');  // 补充解析隧道表路径所需的参数或表达式
  if (absolute) {  // 解析隧道表路径，检查absolute是否成立
    return tunnels_file_;  // 解析隧道表路径，返回tunnels_file_
  }  // 结束条件分支（解析隧道表路径）
  try {  // 为解析隧道表路径设置异常处理范围
    const auto share = ament_index_cpp::get_package_share_directory(package_);  // 解析隧道表路径，设置share
    return share + "/" + tunnels_file_;  // 解析隧道表路径，返回表达式的计算结果
  } catch (const std::exception & e) {  // 捕获异常并进入错误处理分支
    RCLCPP_ERROR(  // 输出诊断信息，记录解析隧道表路径的情况
      get_node()->get_logger(),  // 调用get_node完成解析隧道表路径中的当前步骤
      "[%s] cannot find package '%s' (%s): '%s' is taken as a working-directory path",  // 提供解析隧道表路径所需的文本内容
      get_plugin_name().c_str(), package_.c_str(), e.what(), tunnels_file_.c_str());  // 调用get_plugin_name完成解析隧道表路径中的当前步骤
    return tunnels_file_;  // 解析隧道表路径，返回tunnels_file_
  }  // 结束异常处理
}  // 结束解析隧道表路径的当前作用域

unsigned char  // 声明char，用于解析隧道表路径
TunnelCostmapFilter::costAtLateral(double lateral, double half_width) const  // 定义函数，用于按偏离轴线的距离计算代价
{  // 开始按偏离轴线的距离计算代价
  const double axis = static_cast<double>(cost_axis_);  // 按偏离轴线的距离计算代价，设置通道轴向
  const double edge = static_cast<double>(cost_edge_);  // 按偏离轴线的距离计算代价，设置edge
  if (half_width <= axis_band_ + 1e-9) {  // 按偏离轴线的距离计算代价，检查横向半宽不大于axis_band_ + 1e-9是否成立
    return static_cast<unsigned char>(cost_axis_);  // 按偏离轴线的距离计算代价，返回表达式的计算结果
  }  // 结束条件分支（按偏离轴线的距离计算代价）
  const double t = std::clamp((lateral - axis_band_) / (half_width - axis_band_), 0.0, 1.0);  // 去掉中心带宽度，再按剩余宽度归一化横向距离
  const double cost = axis + (edge - axis) * t * t;  // 平方插值让靠近轴线处的代价增长更慢
  return static_cast<unsigned char>(std::clamp(cost, 0.0, static_cast<double>(MAX_NON_OBSTACLE)));  // 按偏离轴线的距离计算代价，返回限制在上下界之间的值
}  // 结束按偏离轴线的距离计算代价的当前作用域

bool  // 补充按偏离轴线的距离计算代价所需的参数或表达式
TunnelCostmapFilter::maskMatches(const Costmap2D & map) const  // 定义函数，用于判断缓存是否仍匹配
{  // 开始判断缓存是否仍匹配
  return mask_ready_ &&  // 判断缓存是否仍匹配，返回mask_ready_ &&
         mask_size_x_ == map.getSizeInCellsX() &&  // 合并判断缓存是否仍匹配的判定条件
         mask_size_y_ == map.getSizeInCellsY() &&  // 合并判断缓存是否仍匹配的判定条件
         std::fabs(mask_resolution_ - map.getResolution()) < 1e-9 &&  // 调用标准库完成判断缓存是否仍匹配
         std::fabs(mask_origin_x_ - map.getOriginX()) < 1e-9 &&  // 调用标准库完成判断缓存是否仍匹配
         std::fabs(mask_origin_y_ - map.getOriginY()) < 1e-9;  // 调用std::fabs完成判断缓存是否仍匹配中的当前步骤
}  // 结束判断缓存是否仍匹配的当前作用域

void  // 补充判断缓存是否仍匹配所需的参数或表达式
TunnelCostmapFilter::rebuildMask(const Costmap2D & map)  // 定义函数，用于记录地图几何
{  // 开始记录地图几何
  mask_.clear();  // 清空上次保存的内容，用于记录地图几何
  mask_size_x_ = map.getSizeInCellsX();  // 记录地图几何，设置mask_size_x_
  mask_size_y_ = map.getSizeInCellsY();  // 记录地图几何，设置mask_size_y_
  mask_resolution_ = map.getResolution();  // 记录地图几何，设置mask_resolution_
  mask_origin_x_ = map.getOriginX();  // 记录地图几何，设置mask_origin_x_
  mask_origin_y_ = map.getOriginY();  // 记录地图几何，设置mask_origin_y_

  easynav_tunnel::BoreGrid grid;  // 声明占据栅格，用于记录地图几何
  grid.origin_x = mask_origin_x_;  // 记录地图几何，设置地图原点横坐标
  grid.origin_y = mask_origin_y_;  // 记录地图几何，设置地图原点纵坐标
  grid.resolution = mask_resolution_;  // 记录地图几何，设置每格边长
  grid.size_x = mask_size_x_;  // 记录地图几何，设置grid.size_x
  grid.size_y = mask_size_y_;  // 记录地图几何，设置grid.size_y

  easynav_tunnel::BorePaint paint;  // 声明paint，用于配置掩膜形状
  paint.width_scale = width_scale_;  // 配置掩膜形状，设置paint.width_scale
  paint.margin = margin_;  // 配置掩膜形状，设置预留间隙
  paint.lead_in = lead_in_;  // 配置掩膜形状，设置入口前延伸距离
  paint.lead_out = lead_out_;  // 配置掩膜形状，设置出口后延伸距离
  paint.axis_band = axis_band_;  // 配置掩膜形状，设置paint.axis_band

  std::vector<easynav_tunnel::BoreCell> cells;  // 声明cells，用于配置掩膜形状
  for (const auto & bore : bores_) {  // 逐个读取bores_中的元素以缓存每个栅格的目标代价
    if (block_covered_bores_ && bore.openSky()) {  // 缓存每个栅格的目标代价，排除该候选项，继续检查下一项
      continue;  // 跳到下一次迭代（缓存每个栅格的目标代价）
    }  // 结束条件分支（缓存每个栅格的目标代价）
    easynav_tunnel::collectBoreCells(bore, grid, paint, cells);  // 调用easynav_tunnel::collectBoreCells完成缓存每个栅格的目标代价中的当前步骤
    const double half_width = easynav_tunnel::boreHalfWidth(bore, paint);  // 缓存每个栅格的目标代价，设置横向半宽
    for (const auto & cell : cells) {  // 逐个读取cells中的元素以缓存每个栅格的目标代价
      MaskCell mask_cell;  // 声明mask_cell，用于缓存每个栅格的目标代价
      mask_cell.mx = cell.mx;  // 缓存每个栅格的目标代价，设置mask_cell.mx
      mask_cell.my = cell.my;  // 缓存每个栅格的目标代价，设置mask_cell.my
      mask_cell.cost = block_covered_bores_ ? LETHAL_OBSTACLE :  // 缓存每个栅格的目标代价，根据条件选取cost
        costAtLateral(cell.lateral, half_width);  // 调用costAtLateral完成缓存每个栅格的目标代价中的当前步骤
      mask_.push_back(mask_cell);  // 向序列末尾追加元素，用于缓存每个栅格的目标代价
    }  // 结束遍历（缓存每个栅格的目标代价）
    RCLCPP_INFO(  // 输出诊断信息，记录缓存每个栅格的目标代价的情况
      get_node()->get_logger(), "[%s] bore '%s': %zu cells repainted (half width %.3f m)",  // 调用get_node完成缓存每个栅格的目标代价中的当前步骤
      get_plugin_name().c_str(), bore.name.c_str(), cells.size(), half_width);  // 调用get_plugin_name完成缓存每个栅格的目标代价中的当前步骤
  }  // 结束遍历（缓存每个栅格的目标代价）

  // A mask that would wedge the plan is worse than no mask: keep it only when the
  // cheapest cell is still cheaper than an inscribed obstacle.
  if (!block_covered_bores_ && !mask_.empty()) {  // 核对最小代价，判断容器是否为空
    unsigned char cheapest = LETHAL_OBSTACLE;  // 核对最小代价，设置cheapest
    for (const auto & cell : mask_) {  // 逐个读取mask_中的元素以核对最小代价
      cheapest = std::min(cheapest, cell.cost);  // 核对最小代价，取较小值得到cheapest
    }  // 结束遍历（核对最小代价）
    if (cheapest >= INSCRIBED_INFLATED_OBSTACLE) {  // 核对最小代价，检查cheapest不小于INSCRIBED_INFLATED_OBSTACLE是否成立
      RCLCPP_ERROR(  // 输出诊断信息，记录核对最小代价的情况
        get_node()->get_logger(),  // 调用get_node完成核对最小代价中的当前步骤
        "[%s] cheapest bore cost is %u (>= %u): the planner would still refuse to enter. "  // 提供核对最小代价所需的文本内容
        "Lower cost.axis/cost.edge.", get_plugin_name().c_str(),  // 提供核对最小代价所需的文本内容
        static_cast<unsigned>(cheapest), static_cast<unsigned>(INSCRIBED_INFLATED_OBSTACLE));  // 补充核对最小代价所需的参数或表达式
    }  // 结束条件分支（核对最小代价）
  }  // 结束条件分支（核对最小代价）
  mask_ready_ = true;  // 将掩膜缓存是否就绪置为真（核对最小代价）
}  // 结束核对最小代价的当前作用域

void  // 补充核对最小代价所需的参数或表达式
TunnelCostmapFilter::update(NavState & nav_state)  // 定义函数，用于获取共享代价地图
{  // 开始获取共享代价地图
  if (!enabled_ || bores_.empty()) {  // 获取共享代价地图，条件成立时提前结束本次调用
    return;  // 结束本次调用（获取共享代价地图）
  }  // 结束条件分支（获取共享代价地图）
  auto map_ptr = nav_state.get_ptr<Costmap2D>("map");  // 获取共享代价地图，设置map_ptr
  if (!map_ptr) {  // 获取共享代价地图，检查map_ptr是否为假
    RCLCPP_WARN_THROTTLE(  // 输出诊断信息，记录获取共享代价地图的情况
      get_node()->get_logger(), *get_node()->get_clock(), 5000,  // 调用get_node完成获取共享代价地图中的当前步骤
      "[%s] no 'map' in the NavState: nothing to repaint", get_plugin_name().c_str());  // 提供获取共享代价地图所需的文本内容
    return;  // 结束本次调用（获取共享代价地图）
  }  // 结束条件分支（获取共享代价地图）
  Costmap2D & map = *map_ptr;  // 获取共享代价地图，设置map

  if (!maskMatches(map)) {  // 地图尺寸、原点或分辨率发生变化时才重新计算格心
    rebuildMask(map);  // 调用rebuildMask完成按需重建掩膜中的当前步骤
  }  // 结束条件分支（按需重建掩膜）
  if (mask_.empty()) {  // 按需重建掩膜，条件成立时提前结束本次调用
    return;  // 结束本次调用（按需重建掩膜）
  }  // 结束条件分支（按需重建掩膜）

  const unsigned char keep = INSCRIBED_INFLATED_OBSTACLE;  // 253: the plan's hard wall  // 保留策略以代价253为高代价值的下界
  for (const auto & cell : mask_) {  // 逐个读取mask_中的元素以按障碍保留策略写回
    if (!clear_obstacles_ && map.getCost(cell.mx, cell.my) >= keep) {  // 不允许覆盖障碍时跳过已有的高代价格
      continue;                                             // respect what perception saw  // 跳到下一次迭代（按障碍保留策略写回）
    }  // 结束条件分支（按障碍保留策略写回）
    map.setCost(cell.mx, cell.my, cell.cost);  // 将缓存的掩膜代价覆盖到对应地图位置
  }  // 结束遍历（按障碍保留策略写回）
  map.touch();  // 通知后续模块地图已修改
}  // 结束按障碍保留策略写回的当前作用域

}  // namespace easynav  // 结束命名空间

#include <pluginlib/class_list_macros.hpp>  // 引入class_list_macros的声明
PLUGINLIB_EXPORT_CLASS(easynav::TunnelCostmapFilter, easynav::CostmapFilter)  // 向pluginlib注册实现，供配置文件按类名加载
