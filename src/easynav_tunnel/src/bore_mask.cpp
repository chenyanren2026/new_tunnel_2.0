// Copyright 2026 tunnel_nav authors. Apache-2.0.
//
// See bore_mask.hpp.  Two things live here and nothing else:
//   * a reader for the `tunnels:` block of tunnels.yaml (the same file the TDT
//     node and the mission manager read, so there is exactly one source of truth);
//   * the rasterisation of one bore onto a costmap of known geometry.
#include "easynav_tunnel/bore_mask.hpp"  // 引入bore_mask的声明

#include <algorithm>  // 引入algorithm的声明
#include <cctype>  // 引入cctype的声明
#include <cmath>  // 引入cmath的声明
#include <cstdlib>  // 引入cstdlib的声明
#include <fstream>  // 引入fstream的声明
#include <sstream>  // 引入sstream的声明
#include <string>  // 引入string的声明
#include <vector>  // 引入vector的声明

namespace easynav_tunnel  // 限定符号作用域
{  // 开始计算洞轴几何

// --------------------------------------------------------------------------- bore
double BoreSpec::length() const  // 定义函数，用于计算洞轴几何
{  // 开始计算洞轴几何
  return std::hypot(x1 - x0, y1 - y0);  // 计算洞轴几何，返回两分量的欧氏长度
}  // 结束计算洞轴几何的当前作用域

double BoreSpec::dir_x() const  // 定义函数，用于计算洞轴几何
{  // 开始计算洞轴几何
  const double len = length();  // 计算洞轴几何，设置len
  return len > 1e-9 ? (x1 - x0) / len : 1.0;  // 计算洞轴几何，返回按条件选出的结果
}  // 结束计算洞轴几何的当前作用域

double BoreSpec::dir_y() const  // 定义函数，用于计算洞轴几何
{  // 开始计算洞轴几何
  const double len = length();  // 计算洞轴几何，设置len
  return len > 1e-9 ? (y1 - y0) / len : 0.0;  // 计算洞轴几何，返回按条件选出的结果
}  // 结束计算洞轴几何的当前作用域

// -------------------------------------------------------------------------- yaml
namespace  // 限制辅助实现仅在当前编译单元可见
{  // 开始计算洞轴几何

struct RawLine  // 定义RawLine，用于保留原始行信息
{  // 开始保留原始行信息
  int number;        // 1-based line number, for error messages  // 声明number，用于保留原始行信息
  int indent;  // 声明indent，用于保留原始行信息
  std::string content;  // 声明content，用于保留原始行信息
};  // 结束保留原始行信息的当前作用域

std::string trim(const std::string & s)  // 定义函数，用于清理首尾空白
{  // 开始清理首尾空白
  std::size_t a = 0;  // 将a设为0，用于清理首尾空白
  std::size_t b = s.size();  // 记录当前元素个数，用于清理首尾空白
  while (a < b && std::isspace(static_cast<unsigned char>(s[a]))) {  // 清理首尾空白，条件成立时继续迭代
    ++a;  // 清理首尾空白，递增a
  }  // 结束循环（清理首尾空白）
  while (b > a && std::isspace(static_cast<unsigned char>(s[b - 1]))) {  // 清理首尾空白，条件成立时继续迭代
    --b;  // 清理首尾空白，递减b
  }  // 结束循环（清理首尾空白）
  return s.substr(a, b - a);  // 清理首尾空白，返回s.substr(a, b - a)
}  // 结束清理首尾空白的当前作用域

std::string stripComment(const std::string & s)  // 定义函数，用于剥离行内注释
{  // 开始剥离行内注释
  for (std::size_t i = 0; i < s.size(); ++i) {  // 剥离行内注释，逐项遍历并更新i
    if (s[i] == '#' && (i == 0 || std::isspace(static_cast<unsigned char>(s[i - 1])))) {  // 综合检查剥离行内注释所依赖的条件
      return s.substr(0, i);  // 剥离行内注释，返回s.substr(0, i)
    }  // 结束条件分支（剥离行内注释）
  }  // 结束遍历（剥离行内注释）
  return s;  // 剥离行内注释，返回s
}  // 结束剥离行内注释的当前作用域

// "12.60" -> 12.6 ; true on success.  Rejects trailing garbage so a typo such as
// "1.0 m" cannot silently become 1.0 (the caller reports the line instead).
bool asDouble(const std::string & text, double * out)  // 定义函数，用于解析有限数
{  // 开始解析有限数
  const std::string t = trim(text);  // 解析有限数，设置t
  if (t.empty()) {  // 解析有限数，不满足要求时返回否
    return false;  // 解析有限数，返回否
  }  // 结束条件分支（解析有限数）
  char * end = nullptr;  // 将end设为nullptr，用于解析有限数
  const double v = std::strtod(t.c_str(), &end);  // 解析有限数，设置v
  if (end == t.c_str() || !std::isfinite(v)) {  // 解析有限数，不满足要求时返回否
    return false;  // 解析有限数，返回否
  }  // 结束条件分支（解析有限数）
  while (*end != '\0' && std::isspace(static_cast<unsigned char>(*end))) {  // 解析有限数，条件成立时继续迭代
    ++end;  // 解析有限数，递增end
  }  // 结束循环（解析有限数）
  if (*end != '\0') {  // 解析有限数，不满足要求时返回否
    return false;  // 解析有限数，返回否
  }  // 结束条件分支（解析有限数）
  *out = v;  // 解析有限数，设置out
  return true;  // 解析有限数，返回是
}  // 结束解析有限数的当前作用域

// "[12.60, 1.075]" -> {12.6, 1.075}
bool asPair(const std::string & text, double * x, double * y)  // 定义函数，用于拆分二维坐标
{  // 开始拆分二维坐标
  const std::string t = trim(text);  // 拆分二维坐标，设置t
  if (t.size() < 3 || t.front() != '[' || t.back() != ']') {  // 拆分二维坐标，不满足要求时返回否
    return false;  // 拆分二维坐标，返回否
  }  // 结束条件分支（拆分二维坐标）
  const std::string body = t.substr(1, t.size() - 2);  // 拆分二维坐标，计算body
  const std::size_t comma = body.find(',');  // 拆分二维坐标，设置comma
  if (comma == std::string::npos) {  // 拆分二维坐标，不满足要求时返回否
    return false;  // 拆分二维坐标，返回否
  }  // 结束条件分支（拆分二维坐标）
  return asDouble(body.substr(0, comma), x) && asDouble(body.substr(comma + 1), y);  // 拆分二维坐标，返回表达式的计算结果
}  // 结束拆分二维坐标的当前作用域

bool asBool(const std::string & text, bool * out)  // 定义函数，用于识别布尔字面量
{  // 开始识别布尔字面量
  const std::string t = trim(text);  // 识别布尔字面量，设置t
  if (t == "true" || t == "yes" || t == "on" || t == "1") {  // 综合检查识别布尔字面量所依赖的条件
    *out = true;  // 将out置为真（识别布尔字面量）
    return true;  // 识别布尔字面量，返回是
  }  // 结束条件分支（识别布尔字面量）
  if (t == "false" || t == "no" || t == "off" || t == "0") {  // 综合检查识别布尔字面量所依赖的条件
    *out = false;  // 将out置为假（识别布尔字面量）
    return true;  // 识别布尔字面量，返回是
  }  // 结束条件分支（识别布尔字面量）
  return false;  // 识别布尔字面量，返回否
}  // 结束识别布尔字面量的当前作用域

struct ParseError  // 定义ParseError，用于识别布尔字面量
{  // 开始识别布尔字面量
  std::string text;  // 声明text，用于识别布尔字面量
};  // 结束识别布尔字面量的当前作用域

bool splitKeyValue(const std::string & content, std::string * key, std::string * value)  // 定义函数，用于拆解键值对
{  // 开始拆解键值对
  const std::size_t colon = content.find(':');  // 拆解键值对，设置colon
  if (colon == std::string::npos) {  // 拆解键值对，不满足要求时返回否
    return false;  // 拆解键值对，返回否
  }  // 结束条件分支（拆解键值对）
  *key = trim(content.substr(0, colon));  // 拆解键值对，设置key
  *value = trim(content.substr(colon + 1));  // 拆解键值对，计算value
  if (key->size() >= 2 && (*key)[0] == '"' && key->back() == '"') {  // 综合检查拆解键值对所依赖的条件
    *key = key->substr(1, key->size() - 2);  // 拆解键值对，计算key
  }  // 结束条件分支（拆解键值对）
  return !key->empty();  // 拆解键值对，返回!key->empty()
}  // 结束拆解键值对的当前作用域

}  // namespace  // 结束命名空间

BoreLoadResult parseBores(const std::string & text)  // 声明parseBores，用于清理隧道表文本
{  // 开始清理隧道表文本
  BoreLoadResult result;  // 声明result，用于清理隧道表文本

  std::vector<RawLine> lines;  // 声明lines，用于清理隧道表文本
  {  // 开始清理隧道表文本
    std::istringstream in(text);  // 建立内存文本流，用于清理隧道表文本
    std::string raw;  // 声明raw，用于清理隧道表文本
    int number = 0;  // 将number设为0，用于清理隧道表文本
    while (std::getline(in, raw)) {  // 清理隧道表文本，条件成立时继续迭代
      ++number;  // 清理隧道表文本，递增number
      if (!raw.empty() && raw.back() == '\r') {  // 清理隧道表文本，判断容器是否为空
        raw.pop_back();  // 调用raw.pop_back完成清理隧道表文本中的当前步骤
      }  // 结束条件分支（清理隧道表文本）
      const std::string body = stripComment(raw);  // 清理隧道表文本，设置body
      const std::string content = trim(body);  // 清理隧道表文本，设置content
      if (content.empty()) {  // 清理隧道表文本，排除该候选项，继续检查下一项
        continue;  // 跳到下一次迭代（清理隧道表文本）
      }  // 结束条件分支（清理隧道表文本）
      int indent = 0;  // 将indent设为0，用于清理隧道表文本
      while (indent < static_cast<int>(body.size()) && body[static_cast<std::size_t>(indent)] == ' ') {  // 清理隧道表文本，条件成立时继续迭代
        ++indent;  // 清理隧道表文本，递增indent
      }  // 结束循环（清理隧道表文本）
      lines.push_back(RawLine{number, indent, content});  // 向序列末尾追加元素，用于清理隧道表文本
    }  // 结束循环（清理隧道表文本）
  }  // 结束清理隧道表文本的当前作用域

  std::size_t i = 0;  // 将i设为0，用于清理隧道表文本
  int block_indent = -1;  // 清理隧道表文本，设置block_indent
  for (; i < lines.size(); ++i) {  // 寻找隧道列表，逐项遍历当前集合
    if (lines[i].content == "tunnels:" || lines[i].content == "bores:") {  // 综合检查寻找隧道列表所依赖的条件
      block_indent = lines[i].indent;  // 寻找隧道列表，设置block_indent
      ++i;  // 寻找隧道列表，递增i
      break;  // 退出当前循环或分支（寻找隧道列表）
    }  // 结束条件分支（寻找隧道列表）
  }  // 结束遍历（寻找隧道列表）
  if (block_indent < 0) {  // 寻找隧道列表，检查block_indent小于0是否成立
    result.error = "no 'tunnels:' block found";  // 寻找隧道列表，设置result.error
    return result;  // 寻找隧道列表，返回处理结果
  }  // 结束条件分支（寻找隧道列表）

  BoreSpec current;  // 声明current，用于寻找隧道列表
  bool have_current = false;  // 将have_current置为假（寻找隧道列表）
  int current_line = 0;  // 将current_line设为0，用于寻找隧道列表

  // Closes the bore being built: validates it and appends it to the result.  A
  // sequence item ("- id: south") both closes the previous bore and opens this one.
  auto flush = [&]() -> void {  // 定义局部回调，用于校验并收录上一条隧道
    if (!have_current) {  // 校验并收录上一条隧道，条件成立时提前结束本次调用
      return;  // 结束本次调用（校验并收录上一条隧道）
    }  // 结束条件分支（校验并收录上一条隧道）
    if (current.length() < 1e-6) {  // 校验并收录上一条隧道，遇到无效输入时抛出异常
      throw ParseError{  // 抛出异常，说明校验并收录上一条隧道失败的原因
        "line " + std::to_string(current_line) + ": bore '" + current.name +  // 提供校验并收录上一条隧道所需的文本内容
        "' has a zero length axis (x0,y0) == (x1,y1)"};  // 提供校验并收录上一条隧道所需的文本内容
    }  // 结束条件分支（校验并收录上一条隧道）
    if (current.width <= 0.0) {  // 校验并收录上一条隧道，遇到无效输入时抛出异常
      throw ParseError{  // 抛出异常，说明校验并收录上一条隧道失败的原因
        "line " + std::to_string(current_line) + ": bore '" + current.name +  // 提供校验并收录上一条隧道所需的文本内容
        "' needs a positive width, got " + std::to_string(current.width)};  // 提供校验并收录上一条隧道所需的文本内容
    }  // 结束条件分支（校验并收录上一条隧道）
    if (current.name.empty()) {  // 校验并收录上一条隧道，判断容器是否为空
      current.name = "tunnel_" + std::to_string(result.bores.size());  // 校验并收录上一条隧道，计算名称
    }  // 结束条件分支（校验并收录上一条隧道）
    result.bores.push_back(current);  // 向序列末尾追加元素，用于校验并收录上一条隧道
    have_current = false;  // 将have_current置为假（校验并收录上一条隧道）
  };  // 结束校验并收录上一条隧道的当前作用域

  try {  // 为校验并收录上一条隧道设置异常处理范围
    for (; i < lines.size(); ++i) {  // 按缩进区分列表项，逐项遍历当前集合
      const RawLine & line = lines[i];  // 按缩进区分列表项，设置line
      if (line.indent <= block_indent) {  // 按缩进区分列表项，达到结束条件时退出循环
        break;                              // end of the tunnels block  // 退出当前循环或分支（按缩进区分列表项）
      }  // 结束条件分支（按缩进区分列表项）
      const bool is_item = line.content[0] == '-' &&  // 按缩进区分列表项，设置is_item
        (line.content.size() == 1 || line.content[1] == ' ');  // 补充按缩进区分列表项所需的参数或表达式
      if (is_item) {  // 按缩进区分列表项，检查is_item是否成立
        flush();  // 调用flush完成按缩进区分列表项中的当前步骤
        current = BoreSpec{};  // 按缩进区分列表项，设置current
        have_current = true;  // 将have_current置为真（按缩进区分列表项）
        current_line = line.number;  // 按缩进区分列表项，设置current_line
        const std::string rest = trim(line.content.substr(1));  // 按缩进区分列表项，设置rest
        if (rest.empty()) {  // 按缩进区分列表项，排除该候选项，继续检查下一项
          continue;  // 跳到下一次迭代（按缩进区分列表项）
        }  // 结束条件分支（按缩进区分列表项）
        std::string key;  // 声明key，用于按缩进区分列表项
        std::string value;  // 声明value，用于按缩进区分列表项
        if (!splitKeyValue(rest, &key, &value)) {  // 按缩进区分列表项，遇到无效输入时抛出异常
          throw ParseError{"line " + std::to_string(line.number) + ": expected 'key: value' after '-'"};  // 抛出异常，说明按缩进区分列表项失败的原因
        }  // 结束条件分支（按缩进区分列表项）
        // Fall through to the shared key handler by rewriting the line in place.
        RawLine synthetic{line.number, block_indent + 2, rest};  // 声明synthetic，用于按缩进区分列表项
        lines[i] = synthetic;  // 按缩进区分列表项，设置lines
        --i;                                // re-enter the loop to parse this key  // 按缩进区分列表项，递减i
        continue;  // 跳到下一次迭代（按缩进区分列表项）
      }  // 结束条件分支（按缩进区分列表项）
      if (!have_current) {  // 按缩进区分列表项，排除该候选项，继续检查下一项
        // Keys before the first '-' belong to the block itself (e.g. a default).
        continue;  // 跳到下一次迭代（按缩进区分列表项）
      }  // 结束条件分支（识别隧道字段）
      std::string key;  // 声明key，用于识别隧道字段
      std::string value;  // 声明value，用于识别隧道字段
      if (!splitKeyValue(line.content, &key, &value)) {  // 识别隧道字段，排除该候选项，继续检查下一项
        continue;                           // tolerate stray prose  // 跳到下一次迭代（识别隧道字段）
      }  // 结束条件分支（识别隧道字段）
      if (key == "name" || key == "id" || key == "tunnel") {  // 识别字段名，选择对应的解析规则
        current.name = value;  // 识别隧道字段，设置名称
      } else if (key == "x0" || key == "y0" || key == "x1" || key == "y1" ||  // 识别隧道字段，前一分支未命中时继续判断
        key == "width" || key == "clearance" || key == "speed_limit")  // 补充识别隧道字段所需的参数或表达式
      {  // 开始识别隧道字段
        double v = 0.0;  // 将v设为0.0，用于识别隧道字段
        if (!asDouble(value, &v)) {  // 识别隧道字段，遇到无效输入时抛出异常
          throw ParseError{  // 抛出异常，说明识别隧道字段失败的原因
            "line " + std::to_string(line.number) + ": '" + key + "' expects a number, got '" +  // 提供识别隧道字段所需的文本内容
            value + "'"};  // 补充识别隧道字段所需的参数或表达式
        }  // 结束条件分支（识别隧道字段）
        if (key == "x0") {  // 识别字段名，选择对应的解析规则
          current.x0 = v;  // 识别隧道字段，设置current.x0
        } else if (key == "y0") {  // 识别隧道字段，前一分支未命中时继续判断
          current.y0 = v;  // 识别隧道字段，设置current.y0
        } else if (key == "x1") {  // 识别隧道字段，前一分支未命中时继续判断
          current.x1 = v;  // 识别隧道字段，设置current.x1
        } else if (key == "y1") {  // 识别隧道字段，前一分支未命中时继续判断
          current.y1 = v;  // 识别隧道字段，设置current.y1
        } else if (key == "width") {  // 识别隧道字段，前一分支未命中时继续判断
          current.width = v;  // 识别隧道字段，设置通道净宽（米）
        } else if (key == "clearance") {  // 识别隧道字段，前一分支未命中时继续判断
          current.clearance = v;  // 识别隧道字段，设置顶部净空（米）
        } else {  // 识别隧道字段，处理其余情况
          current.speed_limit = v;  // 识别隧道字段，设置速度上限
        }  // 结束识别隧道字段的当前作用域
      } else if (key == "p0" || key == "from" || key == "entry") {  // 识别隧道字段，前一分支未命中时继续判断
        if (!asPair(value, &current.x0, &current.y0)) {  // 解析端点坐标，遇到无效输入时抛出异常
          throw ParseError{  // 抛出异常，说明解析端点坐标失败的原因
            "line " + std::to_string(line.number) + ": '" + key + "' expects [x, y], got '" +  // 提供解析端点坐标所需的文本内容
            value + "'"};  // 补充解析端点坐标所需的参数或表达式
        }  // 结束条件分支（解析端点坐标）
      } else if (key == "p1" || key == "to" || key == "exit") {  // 解析端点坐标，前一分支未命中时继续判断
        if (!asPair(value, &current.x1, &current.y1)) {  // 解析端点坐标，遇到无效输入时抛出异常
          throw ParseError{  // 抛出异常，说明解析端点坐标失败的原因
            "line " + std::to_string(line.number) + ": '" + key + "' expects [x, y], got '" +  // 提供解析端点坐标所需的文本内容
            value + "'"};  // 补充解析端点坐标所需的参数或表达式
        }  // 结束条件分支（解析端点坐标）
      } else if (key == "bidirectional") {  // 解析端点坐标，前一分支未命中时继续判断
        bool b = true;  // 将b置为真（解析通行方向）
        if (!asBool(value, &b)) {  // 解析通行方向，遇到无效输入时抛出异常
          throw ParseError{  // 抛出异常，说明解析通行方向失败的原因
            "line " + std::to_string(line.number) + ": 'bidirectional' expects true/false, got '" +  // 提供解析通行方向所需的文本内容
            value + "'"};  // 补充解析通行方向所需的参数或表达式
        }  // 结束条件分支（解析通行方向）
        current.bidirectional = b;  // 解析通行方向，设置是否允许双向通过
      }  // 结束解析通行方向的当前作用域
      // Unknown keys (fold_angle, ...) are read by the TDT node, not here: ignore.
    }  // 结束遍历（解析通行方向）
    flush();  // 调用flush完成汇总解析结果中的当前步骤
  } catch (const ParseError & e) {  // 捕获异常并进入错误处理分支
    result.error = e.text;  // 汇总解析结果，设置result.error
    return result;  // 汇总解析结果，返回处理结果
  }  // 结束异常处理

  if (result.bores.empty()) {  // 汇总解析结果，判断容器是否为空
    result.error = "no bores in the 'tunnels:' block";  // 汇总解析结果，设置result.error
    return result;  // 汇总解析结果，返回处理结果
  }  // 结束条件分支（汇总解析结果）
  result.ok = true;  // 将result.ok置为真（汇总解析结果）
  return result;  // 汇总解析结果，返回处理结果
}  // 结束汇总解析结果的当前作用域

BoreLoadResult loadBores(const std::string & path)  // 声明loadBores，用于从文件读取隧道表
{  // 开始从文件读取隧道表
  BoreLoadResult result;  // 声明result，用于从文件读取隧道表
  std::ifstream file(path);  // 打开输入文件，准备从文件读取隧道表
  if (!file) {  // 从文件读取隧道表，检查file是否为假
    result.error = "cannot open " + path;  // 从文件读取隧道表，计算result.error
    return result;  // 从文件读取隧道表，返回处理结果
  }  // 结束条件分支（从文件读取隧道表）
  std::ostringstream buffer;  // 建立内存文本流，用于从文件读取隧道表
  buffer << file.rdbuf();  // 补充从文件读取隧道表所需的参数或表达式
  return parseBores(buffer.str());  // 从文件读取隧道表，返回表达式的计算结果
}  // 结束从文件读取隧道表的当前作用域

// ------------------------------------------------------------------------- raster
bool BoreGrid::cellOf(double wx, double wy, unsigned * mx, unsigned * my) const  // 定义函数，用于世界坐标转栅格
{  // 开始世界坐标转栅格
  if (resolution <= 0.0) {  // 世界坐标转栅格，不满足要求时返回否
    return false;  // 世界坐标转栅格，返回否
  }  // 结束条件分支（世界坐标转栅格）
  const double fx = (wx - origin_x) / resolution;  // 世界坐标转栅格，计算fx
  const double fy = (wy - origin_y) / resolution;  // 世界坐标转栅格，计算fy
  if (fx < 0.0 || fy < 0.0) {  // 世界坐标转栅格，不满足要求时返回否
    return false;  // 世界坐标转栅格，返回否
  }  // 结束条件分支（世界坐标转栅格）
  const unsigned ix = static_cast<unsigned>(fx);  // 世界坐标转栅格，设置ix
  const unsigned iy = static_cast<unsigned>(fy);  // 世界坐标转栅格，设置iy
  if (ix >= size_x || iy >= size_y) {  // 世界坐标转栅格，不满足要求时返回否
    return false;  // 世界坐标转栅格，返回否
  }  // 结束条件分支（世界坐标转栅格）
  *mx = ix;  // 世界坐标转栅格，设置mx
  *my = iy;  // 世界坐标转栅格，设置my
  return true;  // 世界坐标转栅格，返回是
}  // 结束世界坐标转栅格的当前作用域

void BoreGrid::centreOf(unsigned mx, unsigned my, double * wx, double * wy) const  // 定义函数，用于反算格心坐标
{  // 开始反算格心坐标
  *wx = origin_x + (static_cast<double>(mx) + 0.5) * resolution;  // 反算格心坐标，计算wx
  *wy = origin_y + (static_cast<double>(my) + 0.5) * resolution;  // 反算格心坐标，计算wy
}  // 结束反算格心坐标的当前作用域

double boreHalfWidth(const BoreSpec & bore, const BorePaint & paint)  // 定义函数，用于计算掩膜半宽
{  // 开始计算掩膜半宽
  return std::max(0.0, 0.5 * bore.width * paint.width_scale - paint.margin);  // 计算掩膜半宽，返回候选值中的较大值
}  // 结束计算掩膜半宽的当前作用域

bool insideBore(  // 定义函数，用于判定轴向和横向范围
  const BoreSpec & bore, const BorePaint & paint,  // 指定判定轴向和横向范围所用的数据类型和参数
  double wx, double wy, double * lateral)  // 指定判定轴向和横向范围所用的数据类型和参数
{  // 开始判定轴向和横向范围
  const double dx = wx - bore.x0;  // 判定轴向和横向范围，计算横坐标差
  const double dy = wy - bore.y0;  // 判定轴向和横向范围，计算纵坐标差
  const double ux = bore.dir_x();  // 判定轴向和横向范围，设置ux
  const double uy = bore.dir_y();  // 判定轴向和横向范围，设置uy
  const double s = dx * ux + dy * uy;                  // along the axis  // 判定轴向和横向范围，计算s
  const double d = std::fabs(dx * uy - dy * ux);       // across the axis  // 判定轴向和横向范围，计算d
  if (s < -paint.lead_in || s > bore.length() + paint.lead_out) {  // 判定轴向和横向范围，不满足要求时返回否
    return false;  // 判定轴向和横向范围，返回否
  }  // 结束条件分支（判定轴向和横向范围）
  if (lateral != nullptr) {  // 判定轴向和横向范围，检查对象是否可用
    *lateral = d;  // 判定轴向和横向范围，设置lateral
  }  // 结束条件分支（判定轴向和横向范围）
  return d <= boreHalfWidth(bore, paint);  // 判定轴向和横向范围，返回表达式的计算结果
}  // 结束判定轴向和横向范围的当前作用域

void collectBoreCells(  // 定义函数，用于准备栅格枚举
  const BoreSpec & bore, const BoreGrid & grid, const BorePaint & paint,  // 指定准备栅格枚举所用的数据类型和参数
  std::vector<BoreCell> & out)  // 指定准备栅格枚举所用的数据类型和参数
{  // 开始准备栅格枚举
  out.clear();  // 清空上次保存的内容，用于准备栅格枚举
  const double hw = boreHalfWidth(bore, paint);  // 准备栅格枚举，设置hw
  if (hw <= 0.0 || grid.resolution <= 0.0) {  // 准备栅格枚举，条件成立时提前结束本次调用
    return;  // 结束本次调用（准备栅格枚举）
  }  // 结束条件分支（准备栅格枚举）
  const double ux = bore.dir_x();  // 准备栅格枚举，设置ux
  const double uy = bore.dir_y();  // 准备栅格枚举，设置uy
  const double start_s = -paint.lead_in;  // 准备栅格枚举，设置start_s
  const double end_s = bore.length() + paint.lead_out;  // 准备栅格枚举，计算end_s

  // Bounding box of the (possibly rotated) painted rectangle.
  const double corners_x[4] = {  // 包围盒覆盖旋转矩形，设置corners_x
    bore.x0 + ux * start_s, bore.x0 + ux * start_s, bore.x0 + ux * end_s, bore.x0 + ux * end_s};  // 补充包围盒覆盖旋转矩形所需的参数或表达式
  const double corners_y[4] = {  // 包围盒覆盖旋转矩形，设置corners_y
    bore.y0 + uy * start_s, bore.y0 + uy * start_s, bore.y0 + uy * end_s, bore.y0 + uy * end_s};  // 补充包围盒覆盖旋转矩形所需的参数或表达式
  const double nx = -uy;  // 包围盒覆盖旋转矩形，设置nx
  const double ny = ux;  // 包围盒覆盖旋转矩形，设置ny
  double min_x = corners_x[0];  // 包围盒覆盖旋转矩形，设置min_x
  double max_x = corners_x[0];  // 包围盒覆盖旋转矩形，设置max_x
  double min_y = corners_y[0];  // 包围盒覆盖旋转矩形，设置min_y
  double max_y = corners_y[0];  // 包围盒覆盖旋转矩形，设置max_y
  for (int k = 0; k < 4; ++k) {  // 包围盒覆盖旋转矩形，逐项遍历并更新k
    const double sx = (k % 2 == 0) ? -hw : hw;         // side offset of this corner  // 包围盒覆盖旋转矩形，根据条件选取sx
    const double cx = corners_x[k] + nx * sx;  // 包围盒覆盖旋转矩形，计算cx
    const double cy = corners_y[k] + ny * sx;  // 包围盒覆盖旋转矩形，计算cy
    min_x = std::min(min_x, cx);  // 包围盒覆盖旋转矩形，取较小值得到min_x
    max_x = std::max(max_x, cx);  // 包围盒覆盖旋转矩形，取较大值得到max_x
    min_y = std::min(min_y, cy);  // 包围盒覆盖旋转矩形，取较小值得到min_y
    max_y = std::max(max_y, cy);  // 包围盒覆盖旋转矩形，取较大值得到max_y
  }  // 结束遍历（包围盒覆盖旋转矩形）

  unsigned mx0 = 0;  // 将mx0设为0，用于包围盒覆盖旋转矩形
  unsigned my0 = 0;  // 将my0设为0，用于包围盒覆盖旋转矩形
  unsigned mx1 = 0;  // 将mx1设为0，用于包围盒覆盖旋转矩形
  unsigned my1 = 0;  // 将my1设为0，用于包围盒覆盖旋转矩形
  if (!grid.cellOf(min_x - grid.resolution, min_y - grid.resolution, &mx0, &my0)) {  // 检查grid.cellOf是否返回否，决定如何继续裁剪到地图范围
    // The rectangle starts outside the map: clamp to the map and keep going, the
    // per-cell test below drops whatever is really outside the bore.
    mx0 = (min_x <= grid.origin_x) ? 0 : grid.size_x - 1;  // 裁剪到地图范围，计算mx0
    my0 = (min_y <= grid.origin_y) ? 0 : grid.size_y - 1;  // 裁剪到地图范围，计算my0
  }  // 结束条件分支（裁剪到地图范围）
  if (!grid.cellOf(max_x, max_y, &mx1, &my1)) {  // 检查grid.cellOf是否返回否，决定如何继续裁剪到地图范围
    mx1 = grid.size_x - 1;  // 裁剪到地图范围，计算mx1
    my1 = grid.size_y - 1;  // 裁剪到地图范围，计算my1
  }  // 结束条件分支（裁剪到地图范围）
  if (mx0 > mx1 || my0 > my1) {  // 裁剪到地图范围，条件成立时提前结束本次调用
    return;  // 结束本次调用（裁剪到地图范围）
  }  // 结束条件分支（裁剪到地图范围）

  for (unsigned my = my0; my <= my1; ++my) {  // 筛选落在通道内的格心，逐项遍历并更新my
    for (unsigned mx = mx0; mx <= mx1; ++mx) {  // 筛选落在通道内的格心，逐项遍历并更新mx
      double wx = 0.0;  // 将wx设为0.0，用于筛选落在通道内的格心
      double wy = 0.0;  // 将wy设为0.0，用于筛选落在通道内的格心
      grid.centreOf(mx, my, &wx, &wy);  // 调用grid.centreOf完成筛选落在通道内的格心中的当前步骤
      double lateral = 0.0;  // 将lateral设为0.0，用于筛选落在通道内的格心
      if (!insideBore(bore, paint, wx, wy, &lateral)) {  // 筛选落在通道内的格心，排除该候选项，继续检查下一项
        continue;  // 跳到下一次迭代（筛选落在通道内的格心）
      }  // 结束条件分支（筛选落在通道内的格心）
      const double dx = wx - bore.x0;  // 筛选落在通道内的格心，计算横坐标差
      const double dy = wy - bore.y0;  // 筛选落在通道内的格心，计算纵坐标差
      BoreCell cell;  // 声明cell，用于筛选落在通道内的格心
      cell.mx = mx;  // 筛选落在通道内的格心，设置cell.mx
      cell.my = my;  // 筛选落在通道内的格心，设置cell.my
      cell.lateral = lateral;  // 筛选落在通道内的格心，设置cell.lateral
      cell.s = dx * ux + dy * uy;  // 筛选落在通道内的格心，计算cell.s
      out.push_back(cell);  // 向序列末尾追加元素，用于筛选落在通道内的格心
    }  // 结束遍历（筛选落在通道内的格心）
  }  // 结束遍历（筛选落在通道内的格心）
}  // 结束筛选落在通道内的格心的当前作用域

}  // namespace easynav_tunnel  // 结束命名空间
