// Copyright 2026 tunnel_nav authors. Apache-2.0.
#include "tunnel_nav_core/occupancy_map.hpp"  // 引入occupancy_map的声明

#include <cmath>  // 引入cmath的声明
#include <cstdio>  // 引入cstdio的声明
#include <cstring>  // 引入cstring的声明
#include <fstream>  // 引入fstream的声明
#include <limits>  // 引入limits的声明
#include <sstream>  // 引入sstream的声明

#include "tunnel_nav_core/yaml_lite.hpp"  // 引入yaml_lite的声明

namespace tnav {  // 限定符号作用域
namespace {  // 限制辅助实现仅在当前编译单元可见

struct PgmImage {  // 定义PgmImage，用于灰度图缓存
  int w{0}, h{0}, maxval{255};  // 声明w，用于灰度图缓存
  std::vector<unsigned char> px8;  // 声明px8，用于灰度图缓存
  std::vector<unsigned short> px16;  // 声明px16，用于灰度图缓存
  bool is16{false};  // 声明is16，用于灰度图缓存
};  // 结束结构体定义（灰度图缓存）

bool readToken(std::istream& is, std::string* out) {  // 定义函数，用于跳过PGM注释
  *out = "";  // 跳过PGM注释，设置out
  is >> std::ws;  // 补充跳过PGM注释所需的参数或表达式
  if (is.peek() == '#') {  // 综合检查跳过PGM注释所依赖的条件
    std::string dummy;  // 声明dummy，用于跳过PGM注释
    std::getline(is, dummy);  // 调用std::getline完成跳过PGM注释中的当前步骤
    return readToken(is, out);  // 跳过PGM注释，返回readToken(is, out)
  }  // 结束条件分支（跳过PGM注释）
  is >> *out;  // 补充跳过PGM注释所需的参数或表达式
  return !out->empty();  // 跳过PGM注释，返回!out->empty()
}  // 结束readToken函数

bool loadPgmFile(const std::string& path, PgmImage* img, std::string* err) {  // 定义函数，用于识别图像格式和尺寸
  std::ifstream f(path, std::ios::binary);  // 打开输入文件，准备识别图像格式和尺寸
  if (!f) {  // 识别图像格式和尺寸，检查f是否为假
    *err = "cannot open " + path;  // 识别图像格式和尺寸，计算err
    return false;  // 识别图像格式和尺寸，返回否
  }  // 结束条件分支（识别图像格式和尺寸）
  std::string magic, ws, hs, ms;  // 声明ms，用于识别图像格式和尺寸
  if (!readToken(f, &magic)) {  // 检查readToken是否返回否，决定如何继续识别图像格式和尺寸
    *err = "empty pgm";  // 识别图像格式和尺寸，设置err
    return false;  // 识别图像格式和尺寸，返回否
  }  // 结束条件分支（识别图像格式和尺寸）
  const bool ascii = (magic == "P2");  // 识别图像格式和尺寸，设置ascii
  if (!ascii && magic != "P5") {  // 识别图像格式和尺寸，检查ascii 且 magic不等于"P5"是否为假
    *err = "unsupported pgm magic " + magic;  // 识别图像格式和尺寸，计算err
    return false;  // 识别图像格式和尺寸，返回否
  }  // 结束条件分支（识别图像格式和尺寸）
  if (!readToken(f, &ws) || !readToken(f, &hs) || !readToken(f, &ms)) {  // 检查readToken是否返回否，决定如何继续识别图像格式和尺寸
    *err = "bad pgm header";  // 识别图像格式和尺寸，设置err
    return false;  // 识别图像格式和尺寸，返回否
  }  // 结束条件分支（识别图像格式和尺寸）
  img->w = std::atoi(ws.c_str());  // 识别图像格式和尺寸，设置w
  img->h = std::atoi(hs.c_str());  // 识别图像格式和尺寸，设置h
  img->maxval = std::atoi(ms.c_str());  // 识别图像格式和尺寸，设置maxval
  if (img->w <= 0 || img->h <= 0) {  // 识别图像格式和尺寸，检查img->w不大于0 或 img->h不大于0是否成立
    *err = "bad pgm size";  // 识别图像格式和尺寸，设置err
    return false;  // 识别图像格式和尺寸，返回否
  }  // 结束条件分支（识别图像格式和尺寸）
  const size_t n = static_cast<size_t>(img->w) * static_cast<size_t>(img->h);  // 识别图像格式和尺寸，计算n
  img->is16 = img->maxval > 255;  // 识别图像格式和尺寸，设置is16
  if (img->is16) {  // 识别图像格式和尺寸，检查img->is16是否成立
    img->px16.resize(n);  // 调整容器元素个数，用于识别图像格式和尺寸
    if (ascii) {  // 识别图像格式和尺寸，检查ascii是否成立
      for (size_t i = 0; i < n; ++i) {  // 识别图像格式和尺寸，逐项遍历并更新i
        int v = 0;  // 将v设为0，用于识别图像格式和尺寸
        if (!(f >> v)) {  // 检查是否返回否，决定如何继续识别图像格式和尺寸
          *err = "truncated ascii pgm";  // 解码灰度像素，设置err
          return false;  // 解码灰度像素，返回否
        }  // 结束条件分支（解码灰度像素）
        img->px16[i] = static_cast<unsigned short>(v);  // 解码灰度像素，设置px16
      }  // 结束遍历（解码灰度像素）
    } else {  // 解码灰度像素，处理其余情况
      f.get();  // single whitespace after maxval  // 调用f.get完成解码灰度像素中的当前步骤
      std::vector<unsigned char> raw(n * 2);  // 声明raw，用于解码灰度像素
      f.read(reinterpret_cast<char*>(raw.data()), static_cast<std::streamsize>(raw.size()));  // 调用f.read完成解码灰度像素中的当前步骤
      if (static_cast<size_t>(f.gcount()) != raw.size()) {  // 综合检查解码灰度像素所依赖的条件
        *err = "truncated pgm data";  // 解码灰度像素，设置err
        return false;  // 解码灰度像素，返回否
      }  // 结束条件分支（解码灰度像素）
      for (size_t i = 0; i < n; ++i)  // 解码灰度像素，逐项遍历并更新i
        img->px16[i] = static_cast<unsigned short>((raw[2 * i] << 8) | raw[2 * i + 1]);  // 解码灰度像素，计算px16
    }  // 结束解码灰度像素的当前作用域
  } else {  // 解码灰度像素，处理其余情况
    img->px8.resize(n);  // 调整容器元素个数，用于解码灰度像素
    if (ascii) {  // 解码灰度像素，检查ascii是否成立
      for (size_t i = 0; i < n; ++i) {  // 解码灰度像素，逐项遍历并更新i
        int v = 0;  // 将v设为0，用于解码灰度像素
        if (!(f >> v)) {  // 检查是否返回否，决定如何继续解码灰度像素
          *err = "truncated ascii pgm";  // 解码灰度像素，设置err
          return false;  // 解码灰度像素，返回否
        }  // 结束条件分支（解码灰度像素）
        img->px8[i] = static_cast<unsigned char>(v);  // 解码灰度像素，设置px8
      }  // 结束遍历（解码灰度像素）
    } else {  // 解码灰度像素，处理其余情况
      f.get();  // 调用f.get完成解码灰度像素中的当前步骤
      f.read(reinterpret_cast<char*>(img->px8.data()), static_cast<std::streamsize>(n));  // 调用f.read完成解码灰度像素中的当前步骤
      if (static_cast<size_t>(f.gcount()) != n) {  // 综合检查解码灰度像素所依赖的条件
        *err = "truncated pgm data";  // 解码灰度像素，设置err
        return false;  // 解码灰度像素，返回否
      }  // 结束条件分支（解码灰度像素）
    }  // 结束解码灰度像素的当前作用域
  }  // 结束解码灰度像素的当前作用域
  return true;  // 解码灰度像素，返回是
}  // 结束loadPgmFile函数

}  // namespace  // 结束命名空间

bool OccupancyGrid::loadPgm(const std::string& pgm_path, std::string* err) {  // 定义函数，用于翻转图像行序
  PgmImage img;  // 声明img，用于翻转图像行序
  if (!loadPgmFile(pgm_path, &img, err)) return false;  // 翻转图像行序，条件成立则返回否
  resize(img.w, img.h, 0.05, 0.0, 0.0, 1);  // 调整容器元素个数，用于翻转图像行序
  // PGM rows are stored top-down, grid rows are bottom-up (map_server layout):
  // without this flip the whole field is mirrored about the x axis.
  for (int row = 0; row < img.h; ++row) {  // 翻转图像行序，逐项遍历并更新row
    const int y = img.h - 1 - row;  // 翻转图像行序，计算y
    for (int x = 0; x < img.w; ++x) {  // 翻转图像行序，逐项遍历并更新x
      const size_t src = static_cast<size_t>(row) * static_cast<size_t>(img.w) + static_cast<size_t>(x);  // 翻转图像行序，计算src
      const int v = img.is16 ? img.px16[src] : img.px8[src];  // 翻转图像行序，根据条件选取v
      const double p = 1.0 - static_cast<double>(v) / static_cast<double>(img.maxval);  // 翻转图像行序，计算p
      cells_[static_cast<size_t>(y) * static_cast<size_t>(img.w) + static_cast<size_t>(x)] =  // 翻转图像行序，设置cells_
          (p > 0.65) ? 1 : (p < 0.25 ? 0 : -1);  // 补充翻转图像行序所需的参数或表达式
    }  // 结束遍历（翻转图像行序）
  }  // 结束遍历（翻转图像行序）
  return true;  // 翻转图像行序，返回是
}  // 结束loadPgm函数

bool OccupancyGrid::load(const std::string& yaml_path, std::string* err) {  // 定义函数，用于解析地图元数据
  Yaml root;  // 声明root，用于解析地图元数据
  std::string yerr;  // 声明yerr，用于解析地图元数据
  if (!Yaml::loadFile(yaml_path, &root, &yerr)) {  // 检查Yaml::loadFile是否返回否，决定如何继续解析地图元数据
    *err = yerr;  // 解析地图元数据，设置err
    return false;  // 解析地图元数据，返回否
  }  // 结束条件分支（解析地图元数据）
  std::string image = root.str("image", "");  // 解析地图元数据，设置image
  if (image.empty()) {  // 解析地图元数据，判断容器是否为空
    *err = "map yaml has no image";  // 解析地图元数据，设置err
    return false;  // 解析地图元数据，返回否
  }  // 结束条件分支（解析地图元数据）
  // image path is relative to the yaml file directory
  std::string dir;  // 声明dir，用于定位相对图像路径
  const size_t slash = yaml_path.find_last_of("/\\");  // 定位相对图像路径，设置slash
  if (slash != std::string::npos) dir = yaml_path.substr(0, slash + 1);  // 定位相对图像路径，判断是否进入该分支
  if (!image.empty() && image[0] != '/' && image[0] != '\\' && (image.size() < 2 || image[1] != ':'))  // 定位相对图像路径，判断容器是否为空
    image = dir + image;  // 定位相对图像路径，计算image

  const double res = root.num("resolution", 0.05);  // 定位相对图像路径，设置res
  const double negate = root.num("negate", 0.0);  // 定位相对图像路径，设置negate
  const double occ_thresh = root.num("occupied_thresh", 0.65);  // 定位相对图像路径，设置occ_thresh
  const double free_thresh = root.num("free_thresh", 0.25);  // 定位相对图像路径，设置free_thresh
  double ox = 0.0, oy = 0.0;  // 定位相对图像路径，设置ox
  if (const Yaml* o = root.find("origin"); o && o->isSeq() && o->size() >= 2) {  // 综合检查定位相对图像路径所依赖的条件
    ox = o->seq()[0].asDouble();  // 按概率阈值划分栅格，设置ox
    oy = o->seq()[1].asDouble();  // 按概率阈值划分栅格，设置oy
  }  // 结束条件分支（按概率阈值划分栅格）

  PgmImage img;  // 声明img，用于按概率阈值划分栅格
  if (!loadPgmFile(image, &img, err)) return false;  // 按概率阈值划分栅格，条件成立则返回否
  resize(img.w, img.h, res, ox, oy, 1);  // 调整容器元素个数，用于按概率阈值划分栅格
  for (int row = 0; row < img.h; ++row) {  // 按概率阈值划分栅格，逐项遍历并更新row
    const int y = img.h - 1 - row;  // PGM rows are top-down, grid rows bottom-up  // 按概率阈值划分栅格，计算y
    for (int x = 0; x < img.w; ++x) {  // 按概率阈值划分栅格，逐项遍历并更新x
      const size_t src = static_cast<size_t>(row) * static_cast<size_t>(img.w) + static_cast<size_t>(x);  // 按概率阈值划分栅格，计算src
      const int v = img.is16 ? img.px16[src] : img.px8[src];  // 按概率阈值划分栅格，根据条件选取v
      const double p = (negate != 0.0 ? static_cast<double>(v)  // 按概率阈值划分栅格，根据条件选取p
                                      : 255.0 - static_cast<double>(v) * 255.0 / static_cast<double>(img.maxval)) /  // 补充按概率阈值划分栅格所需的参数或表达式
                       255.0;  // 补充按概率阈值划分栅格所需的参数或表达式
      const int8_t c = (p > occ_thresh) ? 1 : (p < free_thresh ? 0 : -1);  // 按概率阈值划分栅格，根据条件选取c
      cells_[static_cast<size_t>(y) * static_cast<size_t>(img.w) + static_cast<size_t>(x)] = c;  // 按概率阈值划分栅格，设置cells_
    }  // 结束遍历（按概率阈值划分栅格）
  }  // 结束遍历（按概率阈值划分栅格）
  return true;  // 按概率阈值划分栅格，返回是
}  // 结束load函数

bool OccupancyGrid::savePgm(const std::string& path) const {  // 定义函数，用于导出灰度图
  std::ofstream f(path, std::ios::binary);  // 打开输出文件，准备导出灰度图
  if (!f) return false;  // 导出灰度图，条件成立则返回否
  f << "P5\n" << w_ << " " << h_ << "\n255\n";  // 补充导出灰度图所需的参数或表达式
  std::vector<unsigned char> row(static_cast<size_t>(w_));  // 声明row，用于导出灰度图
  for (int y = h_ - 1; y >= 0; --y) {  // pgm rows are top-down, map rows bottom-up  // 导出灰度图，逐项遍历并更新y
    for (int x = 0; x < w_; ++x) {  // 导出灰度图，逐项遍历并更新x
      const int8_t c = cells_[static_cast<size_t>(y) * static_cast<size_t>(w_) + static_cast<size_t>(x)];  // 导出灰度图，计算c
      row[static_cast<size_t>(x)] = c == 1 ? 0 : (c == 0 ? 254 : 205);  // 导出灰度图，根据条件选取row[static_cast<size_t>(x)]
    }  // 结束遍历（导出灰度图）
    f.write(reinterpret_cast<const char*>(row.data()), static_cast<std::streamsize>(row.size()));  // 调用f.write完成导出灰度图中的当前步骤
  }  // 结束遍历（导出灰度图）
  return true;  // 导出灰度图，返回是
}  // 结束savePgm函数

// ------------------------------------------------------------------------- EDT
void distanceTransform2D(const std::vector<float>& f, int w, int h, std::vector<float>* out) {  // 定义函数，用于计算平方距离变换
  out->assign(static_cast<size_t>(w) * static_cast<size_t>(h), 0.0f);  // 调用assign完成计算平方距离变换中的当前步骤
  if (w <= 0 || h <= 0) return;  // 计算平方距离变换，满足条件则提前返回
  const float kInf = std::numeric_limits<float>::max() / 4.0f;  // 计算平方距离变换，计算kInf
  std::vector<float> col(static_cast<size_t>(w) * static_cast<size_t>(h), kInf);  // 构造数组存放计算平方距离变换所需的数据
  std::vector<float> line(static_cast<size_t>(std::max(w, h)), 0.0f);  // 构造数组存放计算平方距离变换所需的数据
  std::vector<float> dst(static_cast<size_t>(std::max(w, h)), 0.0f);  // 构造数组存放计算平方距离变换所需的数据
  std::vector<int> v(static_cast<size_t>(std::max(w, h)), 0);  // 存放一维抛物线下包络的候选中心下标
  std::vector<float> z(static_cast<size_t>(std::max(w, h)) + 1, 0.0f);  // 保存相邻候选抛物线的切换位置

  auto edt1d = [&](int n) {  // 定义局部回调，用于计算平方距离变换
    int k = 0;  // 将k设为0，用于计算平方距离变换
    v[0] = 0;  // 将v[0]设为0，用于计算平方距离变换
    z[0] = -1.0f;  // 计算平方距离变换，设置z
    z[1] = 1.0f;  // 计算平方距离变换，设置z
    for (int q = 1; q < n; ++q) {  // 计算平方距离变换，逐项遍历并更新q
      float s = 0.0f;  // 将s设为0.0f，用于计算平方距离变换
      while (true) {  // 计算平方距离变换，条件成立时继续迭代
        const int p = v[k];  // 计算平方距离变换，设置p
        s = ((line[q] + q * q) - (line[p] + static_cast<float>(p) * p)) / (2.0f * q - 2.0f * p);  // 求新旧抛物线等高处的横坐标
        if (s <= z[k] && k > 0) {  // 计算平方距离变换，检查s不大于z[k] 且 k大于0是否成立
          --k;  // 旧候选没有独占区间，从包络中移除
        } else {  // 计算平方距离变换，处理其余情况
          break;  // 退出当前循环或分支（计算平方距离变换）
        }  // 结束计算平方距离变换的当前作用域
      }  // 结束循环（计算平方距离变换）
      ++k;  // 计算平方距离变换，递增k
      v[k] = q;  // 计算平方距离变换，设置v
      z[k] = s;  // 计算平方距离变换，设置z
      z[k + 1] = 1e30f;  // 计算平方距离变换，设置z
    }  // 结束遍历（计算平方距离变换）
    k = 0;  // 将k设为0，用于计算平方距离变换
    for (int q = 0; q < n; ++q) {  // 计算平方距离变换，逐项遍历并更新q
      while (z[k + 1] < static_cast<float>(q)) ++k;  // 计算平方距离变换，条件成立时继续迭代
      const float dq = static_cast<float>(q - v[k]);  // 计算平方距离变换，计算dq
      dst[q] = dq * dq + line[v[k]];  // 在当前最优抛物线上求距离平方与初值之和
    }  // 结束遍历（计算平方距离变换）
  };  // 结束计算平方距离变换的当前作用域

  for (int x = 0; x < w; ++x) {  // 计算平方距离变换，逐项遍历并更新x
    for (int y = 0; y < h; ++y) line[y] = f[static_cast<size_t>(y) * static_cast<size_t>(w) + static_cast<size_t>(x)];  // 计算平方距离变换，逐项遍历并更新y
    edt1d(h);  // 逐列计算纵向距离平方
    for (int y = 0; y < h; ++y) col[static_cast<size_t>(y) * static_cast<size_t>(w) + static_cast<size_t>(x)] = dst[y];  // 计算平方距离变换，逐项遍历并更新y
  }  // 结束遍历（计算平方距离变换）
  for (int y = 0; y < h; ++y) {  // 计算平方距离变换，逐项遍历并更新y
    for (int x = 0; x < w; ++x) line[x] = col[static_cast<size_t>(y) * static_cast<size_t>(w) + static_cast<size_t>(x)];  // 计算平方距离变换，逐项遍历并更新x
    edt1d(w);  // 在列变换结果上逐行补入横向距离平方
    for (int x = 0; x < w; ++x) (*out)[static_cast<size_t>(y) * static_cast<size_t>(w) + static_cast<size_t>(x)] = dst[x];  // 计算平方距离变换，逐项遍历并更新x
  }  // 结束遍历（计算平方距离变换）
}  // 结束distanceTransform2D函数

// ------------------------------------------------------------------------- ESDF
void Esdf::build(const OccupancyGrid& grid, double max_dist) {  // 定义函数，用于构造障碍物距离场
  w_ = grid.w();  // 构造障碍物距离场，设置w_
  h_ = grid.h();  // 构造障碍物距离场，设置h_
  res_ = grid.resolution();  // 构造障碍物距离场，设置res_
  ox_ = grid.originX();  // 构造障碍物距离场，设置ox_
  oy_ = grid.originY();  // 构造障碍物距离场，设置oy_
  const size_t n = static_cast<size_t>(w_) * static_cast<size_t>(h_);  // 构造障碍物距离场，计算n
  std::vector<float> f(n, 0.0f);  // 构造数组存放构造障碍物距离场所需的数据
  for (size_t i = 0; i < n; ++i) {  // 构造障碍物距离场，逐项遍历并更新i
    const int8_t c = grid.cells()[i];  // 构造障碍物距离场，设置c
    f[i] = (c == 1) ? 0.0f : std::numeric_limits<float>::max() / 4.0f;  // 构造障碍物距离场，计算f
  }  // 结束遍历（构造障碍物距离场）
  std::vector<float> d;  // 声明d，用于构造障碍物距离场
  distanceTransform2D(f, w_, h_, &d);  // 调用distanceTransform2D完成构造障碍物距离场中的当前步骤
  d_ = d;  // 构造障碍物距离场，设置d_
  const float maxc = static_cast<float>(max_dist / res_);  // 构造障碍物距离场，计算maxc
  for (size_t i = 0; i < n; ++i) {  // 构造障碍物距离场，逐项遍历并更新i
    const float m = std::sqrt(std::max(0.0f, d_[i])) * static_cast<float>(res_);  // 构造障碍物距离场，开平方得到m
    d_[i] = std::min(m, static_cast<float>(max_dist));  // 构造障碍物距离场，取较小值得到d_
    (void)maxc;  // 补充构造障碍物距离场所需的参数或表达式
  }  // 结束遍历（构造障碍物距离场）
}  // 结束build函数

double Esdf::atCell(int ix, int iy) const {  // 定义函数，用于查询整格距离
  if (ix < 0 || iy < 0 || ix >= w_ || iy >= h_) return 0.0;  // 查询整格距离，满足条件则提前返回
  return static_cast<double>(d_[static_cast<size_t>(iy) * static_cast<size_t>(w_) + static_cast<size_t>(ix)]);  // 查询整格距离，返回表达式的计算结果
}  // 结束atCell函数

double Esdf::at(const Vec2& p) const {  // 定义函数，用于双线性插值
  // Bilinear sampling between cell centres. Nearest-cell lookup makes the field
  // step by a whole cell (5 cm here), which is coarse enough to reject a 0.70 m
  // gap for a 0.60 m footprint; interpolation keeps the gradient usable for A*
  // costs and for corridor half-widths.
  const double fx = (p.x - ox_) / res_ - 0.5;  // 双线性插值，计算fx
  const double fy = (p.y - oy_) / res_ - 0.5;  // 双线性插值，计算fy
  const int ix = static_cast<int>(std::floor(fx));  // 双线性插值，设置ix
  const int iy = static_cast<int>(std::floor(fy));  // 双线性插值，设置iy
  const double tx = fx - ix;  // 双线性插值，计算tx
  const double ty = fy - iy;  // 双线性插值，计算ty
  const double c00 = atCell(ix, iy);  // 双线性插值，设置c00
  const double c10 = atCell(ix + 1, iy);  // 双线性插值，计算c10
  const double c01 = atCell(ix, iy + 1);  // 双线性插值，计算c01
  const double c11 = atCell(ix + 1, iy + 1);  // 双线性插值，计算c11
  const double top = c00 + (c10 - c00) * tx;  // 双线性插值，计算top
  const double bot = c01 + (c11 - c01) * tx;  // 双线性插值，计算bot
  return top + (bot - top) * ty;  // 双线性插值，返回top + (bot - top) * ty
}  // 结束at函数

Vec2 Esdf::gradient(const Vec2& p) const {  // 定义函数，用于估计距离梯度
  const int ix = static_cast<int>(std::floor((p.x - ox_) / res_));  // 估计距离梯度，计算ix
  const int iy = static_cast<int>(std::floor((p.y - oy_) / res_));  // 估计距离梯度，计算iy
  const double dx = atCell(ix + 1, iy) - atCell(ix - 1, iy);  // 估计距离梯度，计算横坐标差
  const double dy = atCell(ix, iy + 1) - atCell(ix, iy - 1);  // 估计距离梯度，计算纵坐标差
  const Vec2 g{dx, dy};  // 声明g，用于估计距离梯度
  const double n = g.norm();  // 估计距离梯度，设置n
  return n > 1e-9 ? g / n : Vec2{0.0, 0.0};  // 估计距离梯度，返回按条件选出的结果
}  // 结束gradient函数

}  // namespace tnav  // 结束命名空间
