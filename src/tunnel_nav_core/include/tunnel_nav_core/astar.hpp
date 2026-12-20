// Copyright 2026 tunnel_nav authors. Apache-2.0.
// Clearance-aware 8-connected A* on the static occupancy grid.
#pragma once  // 防止同一编译单元重复包含此头文件

#include <vector>  // 引入vector的声明

#include "tunnel_nav_core/occupancy_map.hpp"  // 引入occupancy_map的声明
#include "tunnel_nav_core/types.hpp"  // 引入types的声明

namespace tnav {  // 限定符号作用域

struct AStarOptions {  // 定义AStarOptions，用于栅格搜索
  double min_clearance{0.05};   // cells below this are not traversable  // 声明最小间隙（米），用于栅格搜索
  double cost_weight{0.6};      // wall repulsion strength  // 声明近障惩罚权重，用于栅格搜索
  double cost_radius{0.25};     // repulsion only inside this clearance  // 声明近障代价作用半径，用于栅格搜索
  bool allow_unknown{true};     // treat -1 cells as traversable  // 声明是否允许未知格，用于栅格搜索
  int max_expand{600000};       // safety valve  // 声明最大扩展数量，用于栅格搜索
  double heuristic_weight{1.0}; // >1 = weighted A*, faster but suboptimal  // 声明启发项权重，用于栅格搜索
};  // 结束结构体定义（栅格搜索）

struct AStarResult {  // 定义AStarResult，用于栅格搜索
  bool success{false};  // 声明是否成功，用于栅格搜索
  std::string reason;  // 声明原因说明，用于栅格搜索
  std::vector<Vec2> path;   // world coordinates, cell centres + exact endpoints  // 声明路径，用于栅格搜索
  double length{0.0};  // 声明长度（米），用于栅格搜索
  int expanded{0};  // 声明已扩展栅格数，用于栅格搜索
  double ms{0.0};  // 声明ms，用于栅格搜索
};  // 结束结构体定义（栅格搜索）

AStarResult astarSearch(const OccupancyGrid& grid, const Esdf& esdf, const Vec2& start, const Vec2& goal,  // 声明接口，用于栅格搜索
                        const AStarOptions& opt);  // 指定栅格搜索所用的数据类型和参数

// Nearest traversable cell centre to p (search radius max_r). Returns false if none.
bool snapToFree(const OccupancyGrid& grid, const Esdf& esdf, const Vec2& p, double min_clearance, double max_r,  // 声明接口，用于栅格搜索
                Vec2* out);  // 补充栅格搜索所需的参数或表达式

}  // namespace tnav  // 结束命名空间
