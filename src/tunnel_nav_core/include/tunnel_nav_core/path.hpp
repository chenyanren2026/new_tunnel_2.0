// Copyright 2026 tunnel_nav authors. Apache-2.0.
// Polyline helpers: collision queries, shortcutting, resampling, curvature,
// smooth blends and safe-flight-corridor construction.
#pragma once  // 防止同一编译单元重复包含此头文件

#include <vector>  // 引入vector的声明

#include "tunnel_nav_core/occupancy_map.hpp"  // 引入occupancy_map的声明
#include "tunnel_nav_core/types.hpp"  // 引入types的声明

namespace tnav {  // 限定符号作用域

double pathLength(const std::vector<Vec2>& path);  // 声明接口，用于路径几何

// Dense sample of the segment, returns false as soon as a sample is closer than
// `radius` to an obstacle (or inside an occupied cell).
bool segmentFree(const OccupancyGrid& grid, const Esdf& esdf, const Vec2& a, const Vec2& b, double radius,  // 声明接口，用于路径几何
                 double* min_clearance = nullptr);  // 路径几何，设置最小间隙（米）

// Rectangle (half_len along heading, half_width across) must stay `margin` away
// from every obstacle.
bool footprintFree(const OccupancyGrid& grid, const Esdf& esdf, const Pose2& pose, double half_len,  // 声明接口，用于路径几何
                   double half_width, double margin, double* min_clearance = nullptr);  // 路径几何，设置最小间隙（米）

// Greedy line-of-sight shortcutting with a heading-change penalty.
std::vector<Vec2> shortcutPath(const OccupancyGrid& grid, const Esdf& esdf, const std::vector<Vec2>& path,  // 声明接口，用于路径几何
                               double radius, double max_heading_change = 0.9);  // 路径几何，设置max_heading_change

// Uniform arc-length resampling (keeps the first and last point).
// Replace sharp vertices by tangent circular arcs of radius `radius` (clamped
// so neighbouring arcs cannot overlap). A grid path turns in 90 degree steps;
// driven literally that is a cusp at 2.5 m/s.
std::vector<Vec2> roundCorners(const std::vector<Vec2>& path, double radius, double min_angle_deg = 12.0,  // 声明接口，用于路径几何
                               double step_deg = 7.5);  // 路径几何，设置step_deg

// Delete reversal spikes (a point whose two neighbouring segments point more
// than `min_angle` apart). The A* head can leave the start cell backwards when
// its diagonal neighbour is blocked, and a 2 cm hook at the very start of the
// plan turns into a 90 degree heading step that no tracker can follow.
std::vector<Vec2> removeSpikes(const std::vector<Vec2>& path, double min_angle = 1.92);  // 路径几何，设置min_angle

std::vector<Vec2> resamplePath(const std::vector<Vec2>& path, double step);  // 构造数组存放路径几何所需的数据

// Laplacian rubber-band smoother with a hard clearance constraint. Endpoints are
// pinned; every intermediate point is rejected if it would come closer than
// `radius` to an obstacle. This is the cheapest way to obtain a C1 path with
// bounded curvature while staying inside free space.
std::vector<Vec2> smoothPath(const OccupancyGrid& grid, const Esdf& esdf, const std::vector<Vec2>& path,  // 声明接口，用于路径几何
                             double radius, int iterations, double alpha);  // 指定路径几何所用的数据类型和参数

// Fits a circle over a +/- window along the path and returns the curvature at
// every vertex (much less noisy than a 3-point estimate on a resampled line).
std::vector<double> smoothCurvature(const std::vector<Vec2>& path, double window);  // 构造数组存放路径几何所需的数据

// Signed curvature at every vertex (positive = left turn).
std::vector<double> pathCurvature(const std::vector<Vec2>& path);  // 构造数组存放路径几何所需的数据

// Cumulative arc length per vertex.
std::vector<double> pathArcLength(const std::vector<Vec2>& path);  // 构造数组存放路径几何所需的数据

// Cubic Hermite blend from (p0, yaw0) to (p1, yaw1) with tangent scale k in
// (0, 1]; appends samples (excluding p0, including p1).
void appendHermite(std::vector<Vec2>* path, const Vec2& p0, double yaw0, const Vec2& p1, double yaw1, double k,  // 声明接口，用于路径几何
                   int samples);  // 指定路径几何所用的数据类型和参数

// Appends a straight segment as uniformly spaced points (excluding the start).
void appendStraight(std::vector<Vec2>* path, const Vec2& p0, const Vec2& p1, double step);  // 声明接口，用于路径几何

// Builds a chain of overlapping, clearance-verified oriented boxes that covers
// the path. `max_half_width` caps the lateral extent, `max_half_len` the
// longitudinal one.
std::vector<Box2> buildCorridor(const OccupancyGrid& grid, const Esdf& esdf, const std::vector<Vec2>& path,  // 声明接口，用于路径几何
                                double max_half_width, double max_half_len, double overlap, double margin);  // 指定路径几何所用的数据类型和参数

// True if p is inside at least one box with `margin` to spare.
bool corridorContains(const std::vector<Box2>& corridor, const Vec2& p, double margin = 0.0);  // 路径几何，设置预留间隙
double corridorMargin(const std::vector<Box2>& corridor, const Vec2& p);  // max depth over boxes  // 声明接口，用于路径几何

}  // namespace tnav  // 结束命名空间
