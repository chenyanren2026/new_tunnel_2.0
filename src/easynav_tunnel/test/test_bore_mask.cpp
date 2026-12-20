// Copyright 2026 tunnel_nav authors. Apache-2.0.
//
// Selftest for the ROS-free half of easynav_tunnel (the bore rasterisation and the
// tunnels.yaml reader).  It builds two ways on purpose:
//   * build_native.ps1 -> build_native/easynav_tunnel_selftest.exe (no ROS, Windows)
//   * colcon / ctest    -> test_bore_mask (ament package, Linux)
// so the numbers the costmap filter relies on stay testable without a ROS install.
#include <algorithm>  // 引入algorithm的声明
#include <cmath>  // 引入cmath的声明
#include <cstdio>  // 引入cstdio的声明
#include <string>  // 引入string的声明
#include <vector>  // 引入vector的声明

#include "easynav_tunnel/bore_mask.hpp"  // 引入bore_mask的声明

// Injected by build_native.ps1 / CMake so the real field file can be checked too.
// Passed unquoted (-DTUNNEL_NAV_SOURCE_DIR=C:/path/to/repo) and stringised here so
// the Windows shell never has to survive nested quotes.
#ifndef TUNNEL_NAV_SOURCE_DIR  // 按编译环境选择实现
#define TUNNEL_NAV_SOURCE_DIR .  // 按编译环境选择实现
#endif  // 按编译环境选择实现
#define TNAV_STRINGIFY_2(x) #x  // 按编译环境选择实现
#define TNAV_STRINGIFY(x) TNAV_STRINGIFY_2(x)  // 按编译环境选择实现
#define TNAV_SOURCE_DIR TNAV_STRINGIFY(TUNNEL_NAV_SOURCE_DIR)  // 按编译环境选择实现

namespace  // 限制辅助实现仅在当前编译单元可见
{  // 开始累计测试失败数

int g_failures = 0;  // 将g_failures设为0，用于累计测试失败数

void check(bool ok, const std::string & what)  // 定义函数，用于累计测试失败数
{  // 开始累计测试失败数
  if (!ok) {  // 累计测试失败数，检查ok是否为假
    ++g_failures;  // 累计测试失败数，递增g_failures
    std::printf("FAIL %s\n", what.c_str());  // 输出诊断信息，记录累计测试失败数的情况
  }  // 结束条件分支（累计测试失败数）
}  // 结束累计测试失败数的当前作用域

void checkNear(double got, double want, double tol, const std::string & what)  // 定义函数，用于累计测试失败数
{  // 开始累计测试失败数
  if (!(std::fabs(got - want) <= tol)) {  // 检查是否返回否，决定如何继续累计测试失败数
    ++g_failures;  // 累计测试失败数，递增g_failures
    std::printf("FAIL %s: got %.6f want %.6f (tol %.6f)\n",  // 调用标准库完成累计测试失败数
      what.c_str(), got, want, tol);  // 调用what.c_str完成累计测试失败数中的当前步骤
  }  // 结束条件分支（累计测试失败数）
}  // 结束累计测试失败数的当前作用域

const char * kYaml =  // 构造隧道表样例，设置kYaml
  "# two bores, one of them written with the p0/p1 spelling\n"  // 提供构造隧道表样例所需的文本内容
  "tunnels:\n"  // 提供构造隧道表样例所需的文本内容
  "  - id: south\n"  // 提供构造隧道表样例所需的文本内容
  "    x0: 12.60\n"  // 提供构造隧道表样例所需的文本内容
  "    y0: 1.075\n"  // 提供构造隧道表样例所需的文本内容
  "    x1: 15.45\n"  // 提供构造隧道表样例所需的文本内容
  "    y1: 1.075\n"  // 提供构造隧道表样例所需的文本内容
  "    width: 0.75\n"  // 提供构造隧道表样例所需的文本内容
  "    clearance: 0.30\n"  // 提供构造隧道表样例所需的文本内容
  "    speed_limit: 2.2\n"  // 提供构造隧道表样例所需的文本内容
  "    bidirectional: true\n"  // 提供构造隧道表样例所需的文本内容
  "  - p0: [9.55, 8.85]\n"  // 提供构造隧道表样例所需的文本内容
  "    p1: [9.55, 7.40]\n"  // 提供构造隧道表样例所需的文本内容
  "    width: 0.80   # nominal, hand edited\n"  // 提供构造隧道表样例所需的文本内容
  "    clearance: 99.0\n";  // 提供构造隧道表样例所需的文本内容

void testYaml()  // 定义函数，用于测试解析和错误处理
{  // 开始测试解析和错误处理
  const auto parsed = easynav_tunnel::parseBores(kYaml);  // 测试解析和错误处理，设置parsed
  check(parsed.ok, "parseBores ok: " + parsed.error);  // 核验测试解析和错误处理的实际结果是否符合预期
  check(parsed.bores.size() == 2, "two bores");  // 核验测试解析和错误处理的实际结果是否符合预期
  if (parsed.bores.size() != 2) {  // 测试解析和错误处理，条件成立时提前结束本次调用
    return;  // 结束本次调用（测试解析和错误处理）
  }  // 结束条件分支（测试解析和错误处理）
  const auto & a = parsed.bores[0];  // 测试解析和错误处理，设置a
  check(a.name == "south", "first bore name");  // 核验测试解析和错误处理的实际结果是否符合预期
  checkNear(a.length(), 2.85, 1e-9, "south length");  // 核验测试解析和错误处理的实际结果是否符合预期
  checkNear(a.width, 0.75, 1e-9, "south width");  // 核验测试解析和错误处理的实际结果是否符合预期
  checkNear(a.clearance, 0.30, 1e-9, "south clearance");  // 核验测试解析和错误处理的实际结果是否符合预期
  checkNear(a.speed_limit, 2.2, 1e-9, "south speed limit");  // 核验测试解析和错误处理的实际结果是否符合预期
  check(a.bidirectional, "south bidirectional");  // 核验测试解析和错误处理的实际结果是否符合预期
  check(!a.openSky(), "south is roofed");  // 核验测试解析和错误处理的实际结果是否符合预期
  checkNear(a.dir_x(), 1.0, 1e-12, "south axis +x");  // 核验测试解析和错误处理的实际结果是否符合预期
  checkNear(a.dir_y(), 0.0, 1e-12, "south axis +y");  // 核验测试解析和错误处理的实际结果是否符合预期

  const auto & b = parsed.bores[1];  // 测试解析和错误处理，设置b
  check(b.name == "tunnel_1", "generated name: " + b.name);  // 核验测试解析和错误处理的实际结果是否符合预期
  checkNear(b.x0, 9.55, 1e-9, "p0.x");  // 核验测试解析和错误处理的实际结果是否符合预期
  checkNear(b.y0, 8.85, 1e-9, "p0.y");  // 核验测试解析和错误处理的实际结果是否符合预期
  checkNear(b.y1, 7.40, 1e-9, "p1.y");  // 核验测试解析和错误处理的实际结果是否符合预期
  checkNear(b.length(), 1.45, 1e-9, "west road length");  // 核验测试解析和错误处理的实际结果是否符合预期
  checkNear(b.dir_y(), -1.0, 1e-12, "west road axis -y");  // 核验测试解析和错误处理的实际结果是否符合预期
  check(b.openSky(), "west road has open sky");  // 核验测试解析和错误处理的实际结果是否符合预期

  const auto missing = easynav_tunnel::loadBores("this_file_does_not_exist.yaml");  // 测试解析和错误处理，设置missing
  check(!missing.ok && !missing.error.empty(), "missing file reports an error");  // 核验测试解析和错误处理的实际结果是否符合预期

  const auto broken = easynav_tunnel::parseBores("tunnels:\n  - id: bad\n    x0: nope\n");  // 测试解析和错误处理，计算broken
  check(!broken.ok, "non numeric coordinate is an error");  // 核验测试解析和错误处理的实际结果是否符合预期
  check(broken.error.find("line 3") != std::string::npos, "error names the line: " + broken.error);  // 核验测试解析和错误处理的实际结果是否符合预期

  const auto degenerate = easynav_tunnel::parseBores(  // 测试解析和错误处理，设置degenerate
    "tunnels:\n  - id: dot\n    x0: 1.0\n    y0: 1.0\n    x1: 1.0\n    y1: 1.0\n");  // 提供测试解析和错误处理所需的文本内容
  check(!degenerate.ok, "zero length bore is an error");  // 核验测试解析和错误处理的实际结果是否符合预期

  const auto none = easynav_tunnel::parseBores("map: rmuc_2027\n");  // 测试解析和错误处理，设置none
  check(!none.ok, "no tunnels block is an error");  // 核验测试解析和错误处理的实际结果是否符合预期
}  // 结束测试解析和错误处理的当前作用域

// The real field file, if the caller passes its path.
void testRepoFile(const char * path)  // 定义函数，用于核对仓库隧道表
{  // 开始核对仓库隧道表
  const auto loaded = easynav_tunnel::loadBores(path);  // 核对仓库隧道表，设置loaded
  check(loaded.ok, std::string("repo tunnels.yaml ok: ") + loaded.error);  // 核验核对仓库隧道表的实际结果是否符合预期
  if (!loaded.ok) {  // 核对仓库隧道表，条件成立时提前结束本次调用
    return;  // 结束本次调用（核对仓库隧道表）
  }  // 结束条件分支（核对仓库隧道表）
  check(loaded.bores.size() == 4, "repo file has four bores");  // 核验核对仓库隧道表的实际结果是否符合预期
  int roofed = 0;  // 将roofed设为0，用于核对仓库隧道表
  for (const auto & bore : loaded.bores) {  // 逐个读取loaded.bores中的元素以核对仓库隧道表
    if (!bore.openSky()) {  // 核对仓库隧道表，检查bore.openSky是否为假
      ++roofed;  // 核对仓库隧道表，递增roofed
      checkNear(bore.clearance, 0.30, 1e-9, bore.name + " clearance");  // 核验核对仓库隧道表的实际结果是否符合预期
    }  // 结束条件分支（核对仓库隧道表）
    checkNear(bore.width, 0.75, 1e-9, bore.name + " width");  // 核验核对仓库隧道表的实际结果是否符合预期
  }  // 结束遍历（核对仓库隧道表）
  check(roofed == 2, "two roofed bores (south, north)");  // 核验核对仓库隧道表的实际结果是否符合预期
}  // 结束核对仓库隧道表的当前作用域

// rmuc_2027.pgm: 5 cm cells, origin (-1, -1).  400 x 320 cells over 20 x 16 m.
easynav_tunnel::BoreGrid fieldGrid()  // 定义函数，用于核对仓库隧道表
{  // 开始核对仓库隧道表
  easynav_tunnel::BoreGrid grid;  // 声明占据栅格，用于核对仓库隧道表
  grid.origin_x = -1.0;  // 核对仓库隧道表，设置地图原点横坐标
  grid.origin_y = -1.0;  // 核对仓库隧道表，设置地图原点纵坐标
  grid.resolution = 0.05;  // 核对仓库隧道表，设置每格边长
  grid.size_x = 400;  // 核对仓库隧道表，设置grid.size_x
  grid.size_y = 320;  // 核对仓库隧道表，设置grid.size_y
  return grid;  // 核对仓库隧道表，返回占据栅格
}  // 结束核对仓库隧道表的当前作用域

void testGrid()  // 定义函数，用于验证栅格坐标换算
{  // 开始验证栅格坐标换算
  const auto grid = fieldGrid();  // 验证栅格坐标换算，设置占据栅格
  unsigned mx = 0;  // 将mx设为0，用于验证栅格坐标换算
  unsigned my = 0;  // 将my设为0，用于验证栅格坐标换算
  check(grid.cellOf(-1.0, -1.0, &mx, &my), "origin maps to a cell");  // 核验验证栅格坐标换算的实际结果是否符合预期
  check(mx == 0 && my == 0, "origin is cell (0,0)");  // 核验验证栅格坐标换算的实际结果是否符合预期
  check(!grid.cellOf(-1.05, 0.0, &mx, &my), "west of the map is outside");  // 核验验证栅格坐标换算的实际结果是否符合预期
  check(!grid.cellOf(100.0, 0.0, &mx, &my), "far east is outside");  // 核验验证栅格坐标换算的实际结果是否符合预期
  check(grid.cellOf(12.60, 1.075, &mx, &my), "south mouth is on the map");  // 核验验证栅格坐标换算的实际结果是否符合预期
  check(mx == 272 && my == 41, "south mouth cell: " + std::to_string(mx) + "," + std::to_string(my));  // 核验验证栅格坐标换算的实际结果是否符合预期
  double wx = 0.0;  // 将wx设为0.0，用于验证栅格坐标换算
  double wy = 0.0;  // 将wy设为0.0，用于验证栅格坐标换算
  grid.centreOf(mx, my, &wx, &wy);  // 调用grid.centreOf完成验证栅格坐标换算中的当前步骤
  checkNear(wx, 12.625, 1e-9, "cell centre x");  // 核验验证栅格坐标换算的实际结果是否符合预期
  checkNear(wy, 1.075, 1e-9, "cell centre y");  // 核验验证栅格坐标换算的实际结果是否符合预期
}  // 结束验证栅格坐标换算的当前作用域

void testPaint()  // 定义函数，用于核对掩膜范围
{  // 开始核对掩膜范围
  easynav_tunnel::BoreSpec south;  // 声明south，用于核对掩膜范围
  south.name = "south";  // 核对掩膜范围，设置名称
  south.x0 = 12.60;  // 核对掩膜范围，设置south.x0
  south.y0 = 1.075;  // 核对掩膜范围，设置south.y0
  south.x1 = 15.45;  // 核对掩膜范围，设置south.x1
  south.y1 = 1.075;  // 核对掩膜范围，设置south.y1
  south.width = 0.75;  // 核对掩膜范围，设置通道净宽（米）
  south.clearance = 0.30;  // 核对掩膜范围，设置顶部净空（米）

  const easynav_tunnel::BorePaint paint;  // 声明paint，用于核对掩膜范围
  checkNear(easynav_tunnel::boreHalfWidth(south, paint), 0.355, 1e-9, "half width");  // 核验核对掩膜范围的实际结果是否符合预期

  double lateral = -1.0;  // 核对掩膜范围，设置lateral
  check(easynav_tunnel::insideBore(south, paint, 14.0, 1.075, &lateral), "axis point is inside");  // 核验核对掩膜范围的实际结果是否符合预期
  checkNear(lateral, 0.0, 1e-9, "axis point lateral");  // 核验核对掩膜范围的实际结果是否符合预期
  check(easynav_tunnel::insideBore(south, paint, 14.0, 1.40), "0.325 m off axis is inside");  // 核验核对掩膜范围的实际结果是否符合预期
  check(!easynav_tunnel::insideBore(south, paint, 14.0, 1.50), "0.425 m off axis is outside");  // 核验核对掩膜范围的实际结果是否符合预期
  check(easynav_tunnel::insideBore(south, paint, 12.35, 1.075), "0.25 m outside the mouth is inside");  // 核验核对掩膜范围的实际结果是否符合预期
  check(!easynav_tunnel::insideBore(south, paint, 12.10, 1.075), "0.50 m outside the mouth is outside");  // 核验核对掩膜范围的实际结果是否符合预期

  // The folded robot half width must fit with room to spare.
  check(easynav_tunnel::boreHalfWidth(south, paint) - 0.33 > 0.02, "folded robot fits with >2 cm");  // 核验核对掩膜范围的实际结果是否符合预期

  const auto grid = fieldGrid();  // 核对掩膜范围，设置占据栅格
  std::vector<easynav_tunnel::BoreCell> cells;  // 声明cells，用于核对掩膜范围
  easynav_tunnel::collectBoreCells(south, grid, paint, cells);  // 调用easynav_tunnel::collectBoreCells完成核对掩膜范围中的当前步骤
  // 3.55 m (with lead-ins) x 0.71 m of 5 cm cells.
  check(cells.size() > 700 && cells.size() < 1200,  // 核验核对掩膜范围的实际结果是否符合预期
    "south cell count in range: " + std::to_string(cells.size()));  // 提供核对掩膜范围所需的文本内容
  double worst = 0.0;  // 将worst设为0.0，用于核对掩膜范围
  for (const auto & cell : cells) {  // 逐个读取cells中的元素以核对掩膜范围
    worst = std::max(worst, cell.lateral);  // 核对掩膜范围，取较大值得到worst
    check(cell.s >= -paint.lead_in - 1e-9, "cell s not before the lead-in");  // 核验核对掩膜范围的实际结果是否符合预期
    check(cell.s <= south.length() + paint.lead_out + 1e-9, "cell s not past the lead-out");  // 核验核对掩膜范围的实际结果是否符合预期
    check(grid.contains(cell.mx, cell.my), "cell is on the map");  // 核验核对掩膜范围的实际结果是否符合预期
  }  // 结束遍历（核对掩膜范围）
  checkNear(worst, 0.355, 0.05, "worst lateral of a painted cell");  // 核验核对掩膜范围的实际结果是否符合预期

  // Re-using the vector must not grow it.
  const std::size_t first = cells.size();  // 记录当前元素个数，用于核对掩膜范围
  easynav_tunnel::collectBoreCells(south, grid, paint, cells);  // 调用easynav_tunnel::collectBoreCells完成核对掩膜范围中的当前步骤
  check(cells.size() == first, "second pass is idempotent");  // 核验核对掩膜范围的实际结果是否符合预期

  // A diagonal bore still rasterises inside its own rectangle.
  easynav_tunnel::BoreSpec diagonal;  // 声明diagonal，用于核对掩膜范围
  diagonal.x0 = 5.0;  // 核对掩膜范围，设置diagonal.x0
  diagonal.y0 = 5.0;  // 核对掩膜范围，设置diagonal.y0
  diagonal.x1 = 6.0;  // 核对掩膜范围，设置diagonal.x1
  diagonal.y1 = 6.0;  // 核对掩膜范围，设置diagonal.y1
  diagonal.width = 0.6;  // 核对掩膜范围，设置通道净宽（米）
  easynav_tunnel::collectBoreCells(diagonal, grid, paint, cells);  // 调用easynav_tunnel::collectBoreCells完成核对掩膜范围中的当前步骤
  check(cells.size() > 200, "diagonal cell count: " + std::to_string(cells.size()));  // 核验核对掩膜范围的实际结果是否符合预期
  for (const auto & cell : cells) {  // 逐个读取cells中的元素以核对掩膜范围
    check(cell.lateral <= easynav_tunnel::boreHalfWidth(diagonal, paint) + 1e-9,  // 核验核对掩膜范围的实际结果是否符合预期
      "diagonal cell inside the half width");  // 提供核对掩膜范围所需的文本内容
  }  // 结束遍历（核对掩膜范围）

  // width_scale and margin drive the half width.
  easynav_tunnel::BorePaint narrow;  // 声明narrow，用于核对掩膜范围
  narrow.width_scale = 0.5;  // 核对掩膜范围，设置narrow.width_scale
  checkNear(easynav_tunnel::boreHalfWidth(south, narrow), 0.1675, 1e-9, "half width at 50%");  // 核验核对掩膜范围的实际结果是否符合预期
  easynav_tunnel::BorePaint wide = paint;  // 核对掩膜范围，设置wide
  wide.margin = 0.0;  // 将预留间隙设为0.0，用于核对掩膜范围
  checkNear(easynav_tunnel::boreHalfWidth(south, wide), 0.375, 1e-9, "half width without margin");  // 核验核对掩膜范围的实际结果是否符合预期
}  // 结束核对掩膜范围的当前作用域

void testFieldNumbers()  // 定义函数，用于核验场地尺寸
{  // 开始核验场地尺寸
  // The numbers the filter will paint on the real field map: each bore must leave
  // the folded robot (0.33 m half width) at least 2 cm on both sides, and the
  // painted rectangle must reach past both door frames.
  const auto grid = fieldGrid();  // 核验场地尺寸，设置占据栅格
  const auto loaded = easynav_tunnel::loadBores(  // 核验场地尺寸，设置loaded
    std::string(TNAV_SOURCE_DIR) + "/src/tunnel_nav_ros/config/tunnels.yaml");  // 调用std::string完成核验场地尺寸中的当前步骤
  if (!loaded.ok) {  // 核验场地尺寸，检查loaded.ok是否为假
    std::printf("SKIP field numbers: %s\n", loaded.error.c_str());  // 输出诊断信息，记录核验场地尺寸的情况
    return;  // 结束本次调用（核验场地尺寸）
  }  // 结束条件分支（核验场地尺寸）
  const easynav_tunnel::BorePaint paint;  // 声明paint，用于核验场地尺寸
  std::vector<easynav_tunnel::BoreCell> cells;  // 声明cells，用于核验场地尺寸
  for (const auto & bore : loaded.bores) {  // 逐个读取loaded.bores中的元素以核验场地尺寸
    easynav_tunnel::collectBoreCells(bore, grid, paint, cells);  // 调用easynav_tunnel::collectBoreCells完成核验场地尺寸中的当前步骤
    const double hw = easynav_tunnel::boreHalfWidth(bore, paint);  // 核验场地尺寸，设置hw
    check(hw > 0.33, bore.name + " half width clears the folded robot");  // 核验核验场地尺寸的实际结果是否符合预期
    check(!cells.empty(), bore.name + " paints at least one cell");  // 核验核验场地尺寸的实际结果是否符合预期
    check(static_cast<double>(cells.size()) * grid.resolution * grid.resolution >  // 核验核验场地尺寸的实际结果是否符合预期
      0.7 * bore.length() * 2.0 * hw, bore.name + " painted area is close to the rectangle");  // 补充核验场地尺寸所需的参数或表达式
  }  // 结束遍历（核验场地尺寸）
}  // 结束核验场地尺寸的当前作用域

}  // namespace  // 结束命名空间

int main(int argc, char ** argv)  // 定义函数，用于汇总掩膜测试
{  // 开始汇总掩膜测试
  testYaml();  // 调用testYaml完成汇总掩膜测试中的当前步骤
  testGrid();  // 调用testGrid完成汇总掩膜测试中的当前步骤
  testPaint();  // 调用testPaint完成汇总掩膜测试中的当前步骤
  testFieldNumbers();  // 调用testFieldNumbers完成汇总掩膜测试中的当前步骤
  if (argc > 1) {  // 汇总掩膜测试，检查argc大于1是否成立
    testRepoFile(argv[1]);  // 调用testRepoFile完成汇总掩膜测试中的当前步骤
  }  // 结束条件分支（汇总掩膜测试）

  if (g_failures == 0) {  // 汇总掩膜测试，检查g_failures等于0是否成立
    std::printf("easynav_tunnel bore_mask: all checks passed\n");  // 输出诊断信息，记录汇总掩膜测试的情况
    return 0;  // 汇总掩膜测试，返回0
  }  // 结束条件分支（汇总掩膜测试）
  std::printf("easynav_tunnel bore_mask: %d check(s) failed\n", g_failures);  // 输出诊断信息，记录汇总掩膜测试的情况
  return 1;  // 汇总掩膜测试，返回1
}  // 结束汇总掩膜测试的当前作用域
