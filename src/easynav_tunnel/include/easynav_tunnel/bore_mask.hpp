// Copyright 2026 tunnel_nav authors. Apache-2.0.
//
// The geometry that makes EasyNav's costmap stack see the field's bores as
// drivable instead of as an obstacle.
//
// Nothing in this file depends on ROS on purpose: the same translation unit is
// built twice -- by build_native.ps1 for the Windows selftest
// (src/easynav_tunnel/test/test_bore_mask.cpp) and by the ament package
// (src/easynav_tunnel/CMakeLists.txt) for the live costmap filter.  The filter
// (tunnel_costmap_filter.cpp) is then only the thin ROS adapter around this.
#pragma once  // 防止同一编译单元重复包含此头文件

#include <string>  // 引入string的声明
#include <vector>  // 引入vector的声明

namespace easynav_tunnel  // 限定符号作用域
{  // 开始洞口与栅格掩膜

// One bore, exactly as written in src/tunnel_nav_ros/config/tunnels.yaml.
struct BoreSpec  // 定义BoreSpec，用于洞口与栅格掩膜
{  // 开始洞口与栅格掩膜
  std::string name;  // 声明名称，用于洞口与栅格掩膜
  double x0{0.0};             // entry mouth centre, map frame, m  // 声明x0，用于洞口与栅格掩膜
  double y0{0.0};  // 声明y0，用于洞口与栅格掩膜
  double x1{0.0};             // exit mouth centre  // 声明x1，用于洞口与栅格掩膜
  double y1{0.0};  // 声明y1，用于洞口与栅格掩膜
  double width{0.75};         // clear width between the walls, m  // 声明通道净宽（米），用于洞口与栅格掩膜
  double clearance{0.30};     // clear height under the roof, m (>= 99 = open sky)  // 声明顶部净空（米），用于洞口与栅格掩膜
  double speed_limit{2.5};    // m/s inside the bore  // 声明速度上限，用于洞口与栅格掩膜
  bool bidirectional{true};  // 声明是否允许双向通过，用于洞口与栅格掩膜

  double length() const;  // 声明接口，用于洞口与栅格掩膜
  double dir_x() const;       // unit axis, entry -> exit  // 声明接口，用于洞口与栅格掩膜
  double dir_y() const;  // 声明接口，用于洞口与栅格掩膜
  bool openSky() const {return clearance > 50.0;}  // 直接返回clearance > 50.0
};  // 结束洞口与栅格掩膜的当前作用域

struct BoreLoadResult  // 定义BoreLoadResult，用于洞口与栅格掩膜
{  // 开始洞口与栅格掩膜
  bool ok{false};  // 声明ok，用于洞口与栅格掩膜
  std::string error;          // why ok is false, with the line number  // 声明error，用于洞口与栅格掩膜
  std::vector<BoreSpec> bores;  // 声明通道列表，用于洞口与栅格掩膜
};  // 结束洞口与栅格掩膜的当前作用域

// Reads the `tunnels:` block of tunnels.yaml (flat entries, scalars) and tolerates
// the alternative spellings p0/[from] and name/id so a hand-edited file still works.
BoreLoadResult parseBores(const std::string & text);  // 声明parseBores，用于洞口与栅格掩膜
BoreLoadResult loadBores(const std::string & path);  // 声明loadBores，用于洞口与栅格掩膜

// Costmap geometry, copied out of easynav::Costmap2D so this file stays ROS-free.
struct BoreGrid  // 定义BoreGrid，用于洞口与栅格掩膜
{  // 开始洞口与栅格掩膜
  double origin_x{0.0};       // world position of the (0,0) cell corner  // 声明地图原点横坐标，用于洞口与栅格掩膜
  double origin_y{0.0};  // 声明地图原点纵坐标，用于洞口与栅格掩膜
  double resolution{0.05};  // 声明每格边长，用于洞口与栅格掩膜
  unsigned size_x{0};  // 声明size_x，用于洞口与栅格掩膜
  unsigned size_y{0};  // 声明size_y，用于洞口与栅格掩膜

  bool contains(unsigned mx, unsigned my) const  // 声明接口，用于洞口与栅格掩膜
  {  // 开始洞口与栅格掩膜
    return mx < size_x && my < size_y;  // 洞口与栅格掩膜，返回表达式的计算结果
  }  // 结束洞口与栅格掩膜的当前作用域
  bool cellOf(double wx, double wy, unsigned * mx, unsigned * my) const;  // 声明接口，用于洞口与栅格掩膜
  void centreOf(unsigned mx, unsigned my, double * wx, double * wy) const;  // 声明接口，用于洞口与栅格掩膜
};  // 结束洞口与栅格掩膜的当前作用域

// How a bore is turned into costmap cells.  The default keeps 2 cm off each wall,
// i.e. 0.355 m half width against the 0.33 m folded half width of the robot.
struct BorePaint  // 定义BorePaint，用于洞口与栅格掩膜
{  // 开始洞口与栅格掩膜
  double width_scale{1.0};    // use this fraction of the free width (1.0 = wall to wall)  // 声明width_scale，用于洞口与栅格掩膜
  double margin{0.02};        // stay this far from each wall, m  // 声明预留间隙，用于洞口与栅格掩膜
  double lead_in{0.35};       // also clear this far outside the entry mouth, m  // 声明入口前延伸距离，用于洞口与栅格掩膜
  double lead_out{0.35};      // ... and outside the exit mouth  // 声明出口后延伸距离，用于洞口与栅格掩膜
  double axis_band{0.16};     // half width of the free centre band, m  // 声明axis_band，用于洞口与栅格掩膜
};  // 结束洞口与栅格掩膜的当前作用域

struct BoreCell  // 定义BoreCell，用于洞口与栅格掩膜
{  // 开始洞口与栅格掩膜
  unsigned mx{0};  // 声明mx，用于洞口与栅格掩膜
  unsigned my{0};  // 声明my，用于洞口与栅格掩膜
  double lateral{0.0};        // |distance from the axis|, m  // 声明lateral，用于洞口与栅格掩膜
  double s{0.0};              // arc length from the entry mouth, m (negative in the lead-in)  // 声明s，用于洞口与栅格掩膜
};  // 结束洞口与栅格掩膜的当前作用域

double boreHalfWidth(const BoreSpec & bore, const BorePaint & paint);  // 声明接口，用于洞口与栅格掩膜

// True if the map point lies inside the painted bore, lead-ins included.
// c lateral, when given, receives |distance from the axis|.
bool insideBore(  // 声明接口，用于洞口与栅格掩膜
  const BoreSpec & bore, const BorePaint & paint,  // 指定洞口与栅格掩膜所用的数据类型和参数
  double wx, double wy, double * lateral = nullptr);  // 洞口与栅格掩膜，设置lateral

// The costmap cells of one bore.  c out is cleared first and keeps its capacity,
// so the filter can hold one vector across cycles and allocate only once.
void collectBoreCells(  // 声明接口，用于洞口与栅格掩膜
  const BoreSpec & bore, const BoreGrid & grid, const BorePaint & paint,  // 指定洞口与栅格掩膜所用的数据类型和参数
  std::vector<BoreCell> & out);  // 指定洞口与栅格掩膜所用的数据类型和参数

}  // namespace easynav_tunnel  // 结束命名空间
