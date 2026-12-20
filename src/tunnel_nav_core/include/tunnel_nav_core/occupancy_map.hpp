// Copyright 2026 tunnel_nav authors. Apache-2.0.
// Occupancy grid + exact Euclidean signed distance field (ESDF).
#pragma once  // 防止同一编译单元重复包含此头文件

#include <string>  // 引入string的声明
#include <vector>  // 引入vector的声明

#include "tunnel_nav_core/types.hpp"  // 引入types的声明

namespace tnav {  // 限定符号作用域

// Reads a ROS map_server .pgm/.yaml pair (trinary semantics like map_server:
// p = (negate ? v : 255 - v) / 255; occupied if p > occ_thresh, free if
// p < free_thresh, unknown otherwise).
class OccupancyGrid {  // 定义OccupancyGrid，用于占据地图和距离场
 public:  // 以下接口对调用者开放
  bool load(const std::string& yaml_path, std::string* err);  // 声明接口，用于占据地图和距离场
  bool loadPgm(const std::string& pgm_path, std::string* err);  // 声明接口，用于占据地图和距离场

  int w() const { return w_; }  // 直接返回w_
  int h() const { return h_; }  // 直接返回h_
  double resolution() const { return res_; }  // 直接返回每格边长
  double originX() const { return ox_; }  // 直接返回ox_
  double originY() const { return oy_; }  // 直接返回oy_

  // -1 unknown, 0 free, 1 occupied
  int8_t at(int ix, int iy) const {  // 声明接口，用于占据地图和距离场
    if (ix < 0 || iy < 0 || ix >= w_ || iy >= h_) return 1;  // 占据地图和距离场，满足条件则提前返回
    return cells_[static_cast<size_t>(iy) * static_cast<size_t>(w_) + static_cast<size_t>(ix)];  // 占据地图和距离场，返回表达式的计算结果
  }  // 结束at函数
  Vec2 cellCenter(int ix, int iy) const {  // 声明接口，用于占据地图和距离场
    return {ox_ + (static_cast<double>(ix) + 0.5) * res_, oy_ + (static_cast<double>(iy) + 0.5) * res_};  // 占据地图和距离场，返回表达式的计算结果
  }  // 结束cellCenter函数
  void worldToCell(const Vec2& p, int* ix, int* iy) const {  // 声明接口，用于占据地图和距离场
    *ix = static_cast<int>(std::floor((p.x - ox_) / res_));  // 占据地图和距离场，计算ix
    *iy = static_cast<int>(std::floor((p.y - oy_) / res_));  // 占据地图和距离场，计算iy
  }  // 结束worldToCell函数
  bool inside(const Vec2& p) const {  // 声明接口，用于占据地图和距离场
    return p.x >= ox_ && p.y >= oy_ && p.x < ox_ + w_ * res_ && p.y < oy_ + h_ * res_;  // 占据地图和距离场，返回表达式的计算结果
  }  // 结束inside函数
  bool isFree(const Vec2& p) const {  // 声明接口，用于占据地图和距离场
    int ix, iy;  // 声明iy，用于占据地图和距离场
    worldToCell(p, &ix, &iy);  // 把地图坐标换算为栅格下标，用于占据地图和距离场
    return at(ix, iy) == 0;  // 占据地图和距离场，返回at(ix, iy) == 0
  }  // 结束isFree函数
  bool isOccupied(const Vec2& p) const {  // 声明接口，用于占据地图和距离场
    int ix, iy;  // 声明iy，用于占据地图和距离场
    worldToCell(p, &ix, &iy);  // 把地图坐标换算为栅格下标，用于占据地图和距离场
    return at(ix, iy) == 1;  // 占据地图和距离场，返回at(ix, iy) == 1
  }  // 结束isOccupied函数
  bool isUnknown(const Vec2& p) const {  // 声明接口，用于占据地图和距离场
    int ix, iy;  // 声明iy，用于占据地图和距离场
    worldToCell(p, &ix, &iy);  // 把地图坐标换算为栅格下标，用于占据地图和距离场
    return at(ix, iy) < 0;  // 占据地图和距离场，返回at(ix, iy) < 0
  }  // 结束isUnknown函数
  void set(int ix, int iy, int8_t v) {  // 声明接口，用于占据地图和距离场
    if (ix < 0 || iy < 0 || ix >= w_ || iy >= h_) return;  // 占据地图和距离场，满足条件则提前返回
    cells_[static_cast<size_t>(iy) * static_cast<size_t>(w_) + static_cast<size_t>(ix)] = v;  // 占据地图和距离场，设置cells_
  }  // 结束set函数
  void resize(int w, int h, double res, double ox, double oy, int8_t fill = 1) {  // 声明接口，用于占据地图和距离场
    w_ = w;  // 占据地图和距离场，设置w_
    h_ = h;  // 占据地图和距离场，设置h_
    res_ = res;  // 占据地图和距离场，设置res_
    ox_ = ox;  // 占据地图和距离场，设置ox_
    oy_ = oy;  // 占据地图和距离场，设置oy_
    cells_.assign(static_cast<size_t>(w * h), fill);  // 调用cells_.assign完成占据地图和距离场中的当前步骤
  }  // 结束占据地图和距离场的当前作用域
  const std::vector<int8_t>& cells() const { return cells_; }  // 声明cells，用于占据地图和距离场
  std::vector<int8_t>& cells() { return cells_; }  // 直接返回cells_
  bool savePgm(const std::string& path) const;  // 声明接口，用于占据地图和距离场

 private:  // 以下细节仅在类内部访问
  int w_{0}, h_{0};  // 声明w_，用于占据地图和距离场
  double res_{0.05}, ox_{0.0}, oy_{0.0};  // 声明res_，用于占据地图和距离场
  std::vector<int8_t> cells_;  // 声明cells_，用于占据地图和距离场
};  // 结束类定义（占据地图和距离场）

class Esdf {  // 定义Esdf，用于占据地图和距离场
 public:  // 以下接口对调用者开放
  void build(const OccupancyGrid& grid, double max_dist = 6.0);  // 占据地图和距离场，设置max_dist
  double at(const Vec2& p) const;              // metres, 0 outside map  // 声明接口，用于占据地图和距离场
  double atCell(int ix, int iy) const;  // 声明接口，用于占据地图和距离场
  // gradient pointing away from the nearest obstacle
  Vec2 gradient(const Vec2& p) const;  // 声明gradient，用于占据地图和距离场
  const std::vector<float>& data() const { return d_; }  // 声明data，用于占据地图和距离场
  int w() const { return w_; }  // 直接返回w_
  int h() const { return h_; }  // 直接返回h_
  double resolution() const { return res_; }  // 直接返回每格边长
  double originX() const { return ox_; }  // 直接返回ox_
  double originY() const { return oy_; }  // 直接返回oy_

 private:  // 以下细节仅在类内部访问
  int w_{0}, h_{0};  // 声明w_，用于占据地图和距离场
  double res_{0.05}, ox_{0}, oy_{0};  // 声明res_，用于占据地图和距离场
  std::vector<float> d_;  // 声明d_，用于占据地图和距离场
};  // 结束类定义（占据地图和距离场）

// Exact 2D Euclidean distance transform (Felzenszwalb & Huttenlocher).
void distanceTransform2D(const std::vector<float>& f, int w, int h, std::vector<float>* d);  // 声明接口，用于占据地图和距离场

}  // namespace tnav  // 结束命名空间
