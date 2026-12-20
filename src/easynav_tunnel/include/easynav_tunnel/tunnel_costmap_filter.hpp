// Copyright 2026 tunnel_nav authors. Apache-2.0.
//
// EasyNav CostmapFilter that makes the field bores (tunnels) navigable.
//
// Why this exists.  A 0.75 m bore on a 5 cm costmap, with a robot whose inscribed
// radius is ~0.33 m, has no free cell in it: every cell inside the bore lies within
// the inscribed radius of a wall, so the costmap leg (ObstacleFilter -> InflationFilter)
// paints the whole bore INSCRIBED_INFLATED_OBSTACLE (253) or worse.  A* only expands
// cells with cost < 253, so Nav2 (and EasyNav's own CostmapPlanner) both refuse to
// plan into a bore: the tunnel is, quite literally, an obstacle.
//
// This filter runs last, after the obstacle and inflation passes, and repaints the
// inside of every bore with a cheap gradient (cheapest on the axis, dearer near the
// walls).  It leaves the wall cells outside the painted half width untouched, so the
// bore is still a corridor with walls, just a corridor a plan can enter and follow.
// It also erases whatever the obstacle filter wrote inside the bore: the roof at
// z ~ 0.30 m and the gantry beams project lethal cells onto the bore in the global
// costmap, and they are exactly the cells the robot must drive through.
//
// This filter does *not* drive the robot through a bore: the TDT planner in
// tunnel_nav_ros commits to a trajectory and takes over cmd_vel there.  EasyNav only
// has to reach the door line, and to be able to plan a path that crosses a bore when
// a single goal is sent across one.
#ifndef EASYNAV_TUNNEL__TUNNEL_COSTMAP_FILTER_HPP_  // 按编译环境选择实现
#define EASYNAV_TUNNEL__TUNNEL_COSTMAP_FILTER_HPP_  // 按编译环境选择实现

#include <string>  // 引入string的声明
#include <vector>  // 引入vector的声明

#include "easynav_costmap_common/costmap_2d.hpp"  // 引入costmap_2d的声明
#include "easynav_costmap_common/cost_values.hpp"  // 引入cost_values的声明
#include "easynav_costmap_maps_manager/filters/CostmapFilter.hpp"  // 引入CostmapFilter的声明
#include "easynav_common/types/NavState.hpp"  // 引入NavState的声明

#include "easynav_tunnel/bore_mask.hpp"  // 引入bore_mask的声明

namespace easynav  // 限定符号作用域
{  // 开始代价地图重绘

/// \brief Repaints the inside of every configured bore with navigable costs.
class TunnelCostmapFilter : public CostmapFilter  // 定义TunnelCostmapFilter，用于代价地图重绘
{  // 开始代价地图重绘
public:  // 以下接口对调用者开放
  TunnelCostmapFilter();  // 调用TunnelCostmapFilter完成代价地图重绘中的当前步骤
  ~TunnelCostmapFilter();  // 补充代价地图重绘所需的参数或表达式

  /// \brief Declares and reads the parameters, then loads the bore list.
  void on_initialize() override;  // 声明接口，用于代价地图重绘

  /// \brief Repaints the bores on the dynamic costmap of \p nav_state.
  void update(NavState & nav_state) override;  // 声明接口，用于代价地图重绘

protected:  // 以下成员也可由派生类访问
  /// \brief A cell of the mask, with the cost it must carry.
  struct MaskCell  // 定义MaskCell，用于代价地图重绘
  {  // 开始代价地图重绘
    unsigned int mx;  // 声明mx，用于代价地图重绘
    unsigned int my;  // 声明my，用于代价地图重绘
    unsigned char cost;  // 声明cost，用于代价地图重绘
  };  // 结束代价地图重绘的当前作用域

  /// \brief Rasterises every bore for the current map geometry.  Cheap enough to be
  ///        called once, whenever the map geometry changes.
  void rebuildMask(const Costmap2D & map);  // 声明接口，用于代价地图重绘

  /// \brief True when \p map has the same origin, resolution and size as the mask.
  bool maskMatches(const Costmap2D & map) const;  // 声明接口，用于代价地图重绘

  /// \brief Cost at a given distance from the bore axis (cheap on the axis, dearer
  ///        towards the walls, never close to INSCRIBED_INFLATED_OBSTACLE).
  unsigned char costAtLateral(double lateral, double half_width) const;  // 声明costAtLateral，用于代价地图重绘

  /// \brief Absolute path of the bore table.  A relative \c tunnels_file is looked
  ///        up in the share directory of \c package_ (as CostmapMapsManager does
  ///        for its map), so the same params file works from source and install.
  std::string resolveTunnelsFile();  // 声明接口，用于代价地图重绘

  // --- parameters ---
  std::string package_{"tunnel_nav_ros"};  // 声明package_，用于代价地图重绘
  std::string tunnels_file_;  // 声明tunnels_file_，用于代价地图重绘
  bool enabled_{true};  // 声明enabled_，用于代价地图重绘
  double width_scale_{1.0};  // 声明width_scale_，用于代价地图重绘
  double margin_{0.02};  // 声明预留间隙，用于代价地图重绘
  double lead_in_{0.35};  // 声明入口前延伸距离，用于代价地图重绘
  double lead_out_{0.35};  // 声明出口后延伸距离，用于代价地图重绘
  double axis_band_{0.16};  // 声明axis_band_，用于代价地图重绘
  int64_t cost_axis_{40};  // 声明cost_axis_，用于代价地图重绘
  int64_t cost_edge_{140};  // 声明cost_edge_，用于代价地图重绘
  bool clear_obstacles_{true};  // 声明是否允许覆盖高代价格，用于代价地图重绘
  bool block_covered_bores_{false};  // 声明是否封闭有顶通道，用于代价地图重绘

  // --- loaded data ---
  std::vector<easynav_tunnel::BoreSpec> bores_;  // 声明通道列表，用于代价地图重绘
  std::vector<MaskCell> mask_;  // 声明待重绘栅格，用于代价地图重绘
  bool mask_ready_{false};  // 声明掩膜缓存是否就绪，用于代价地图重绘
  double mask_origin_x_{0.0};  // 声明mask_origin_x_，用于代价地图重绘
  double mask_origin_y_{0.0};  // 声明mask_origin_y_，用于代价地图重绘
  double mask_resolution_{0.0};  // 声明mask_resolution_，用于代价地图重绘
  unsigned int mask_size_x_{0u};  // 声明mask_size_x_，用于代价地图重绘
  unsigned int mask_size_y_{0u};  // 声明mask_size_y_，用于代价地图重绘
};  // 结束代价地图重绘的当前作用域

}  // namespace easynav  // 结束命名空间

#endif  // EASYNAV_TUNNEL__TUNNEL_COSTMAP_FILTER_HPP_  // 按编译环境选择实现
