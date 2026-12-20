// Copyright 2026 tunnel_nav authors. Apache-2.0.
// Minimal YAML subset reader: nested maps, block sequences, flow sequences and
// flow maps, quoted scalars, '#' comments. Enough for tunnels.yaml / planner.yaml
// and for the ROS parameter files we share with nav2. Header only, no deps.
#pragma once  // 防止同一编译单元重复包含此头文件

#include <cctype>  // 引入cctype的声明
#include <cstdlib>  // 引入cstdlib的声明
#include <fstream>  // 引入fstream的声明
#include <sstream>  // 引入sstream的声明
#include <stdexcept>  // 引入stdexcept的声明
#include <string>  // 引入string的声明
#include <vector>  // 引入vector的声明

namespace tnav {  // 限定符号作用域

class Yaml {  // 定义Yaml，用于轻量YAML节点
 public:  // 以下接口对调用者开放
  enum class Type { kNull, kScalar, kMap, kSeq };  // 定义class，用于轻量YAML节点

  Yaml() = default;  // 调用Yaml完成轻量YAML节点中的当前步骤

  static bool loadFile(const std::string& path, Yaml* out, std::string* err) {  // 声明接口，用于读入配置文件
    std::ifstream f(path);  // 打开输入文件，准备读入配置文件
    if (!f) {  // 读入配置文件，检查f是否为假
      if (err) *err = "cannot open " + path;  // 读入配置文件，判断是否进入该分支
      return false;  // 读入配置文件，返回否
    }  // 结束条件分支（读入配置文件）
    std::ostringstream ss;  // 建立内存文本流，用于读入配置文件
    ss << f.rdbuf();  // 补充读入配置文件所需的参数或表达式
    try {  // 为读入配置文件设置异常处理范围
      *out = parse(ss.str());  // 读入配置文件，设置out
    } catch (const std::exception& e) {  // 捕获异常并进入错误处理分支
      if (err) *err = std::string("yaml: ") + e.what();  // 读入配置文件，判断是否进入该分支
      return false;  // 读入配置文件，返回否
    }  // 结束异常处理
    return true;  // 读入配置文件，返回是
  }  // 结束loadFile函数

  static Yaml parse(const std::string& text) {  // 声明接口，用于构建配置树
    std::vector<std::string> lines;  // 声明lines，用于构建配置树
    std::istringstream in(text);  // 建立内存文本流，用于构建配置树
    std::string raw;  // 声明raw，用于构建配置树
    while (std::getline(in, raw)) {  // 构建配置树，条件成立时继续迭代
      if (!raw.empty() && raw.back() == '\r') raw.pop_back();  // 构建配置树，判断容器是否为空
      lines.push_back(raw);  // 向序列末尾追加元素，用于构建配置树
    }  // 结束循环（构建配置树）
    const std::vector<Line> ls = preprocess(lines);  // 构建配置树，设置ls
    size_t i = 0;  // 将i设为0，用于构建配置树
    Yaml root = parseBlock(ls, i, 0);  // 构建配置树，设置root
    return root;  // 构建配置树，返回root
  }  // 结束parse函数

  Type type() const { return type_; }  // 声明type，用于构建配置树
  bool isNull() const { return type_ == Type::kNull; }  // 声明isNull，用于辨别节点类型
  bool isScalar() const { return type_ == Type::kScalar; }  // 声明isScalar，用于辨别节点类型
  bool isMap() const { return type_ == Type::kMap; }  // 声明isMap，用于辨别节点类型
  bool isSeq() const { return type_ == Type::kSeq; }  // 声明isSeq，用于辨别节点类型
  size_t size() const { return (type_ == Type::kMap) ? map_.size() : seq_.size(); }  // 声明size，用于辨别节点类型

  const std::string& scalar() const { return scalar_; }  // 声明scalar，用于辨别节点类型
  const std::vector<std::pair<std::string, Yaml>>& map() const { return map_; }  // 声明map，用于辨别节点类型
  const std::vector<Yaml>& seq() const { return seq_; }  // 声明seq，用于辨别节点类型

  const Yaml* get(const std::string& key) const {  // 声明接口，用于索引配置项
    if (type_ != Type::kMap) return nullptr;  // 索引配置项，满足条件则提前返回
    for (const auto& kv : map_)  // 逐个读取map_中的元素以索引配置项
      if (kv.first == key) return &kv.second;  // 索引配置项，满足条件则提前返回
    return nullptr;  // 索引配置项，返回nullptr
  }  // 结束get函数

  // dotted path: "tunnels.0.width"
  const Yaml* find(const std::string& path) const {  // 声明接口，用于索引配置项
    const Yaml* cur = this;  // 索引配置项，设置cur
    size_t pos = 0;  // 将pos设为0，用于索引配置项
    while (cur && pos <= path.size()) {  // 索引配置项，条件成立时继续迭代
      size_t dot = path.find('.', pos);  // 索引配置项，设置dot
      const std::string key = path.substr(pos, dot == std::string::npos ? std::string::npos : dot - pos);  // 索引配置项，计算key
      if (key.empty()) return nullptr;  // 索引配置项，满足条件则提前返回
      if (cur->type_ == Type::kMap) {  // 索引配置项，检查cur->type_等于Type::kMap是否成立
        cur = cur->get(key);  // 索引配置项，设置cur
      } else if (cur->type_ == Type::kSeq) {  // 索引配置项，前一分支未命中时继续判断
        char* end = nullptr;  // 将end设为nullptr，用于索引配置项
        const long idx = std::strtol(key.c_str(), &end, 10);  // 索引配置项，设置idx
        if (!end || *end != '\0' || idx < 0 || static_cast<size_t>(idx) >= cur->seq_.size()) return nullptr;  // 索引配置项，满足条件则提前返回
        cur = &cur->seq_[static_cast<size_t>(idx)];  // 索引配置项，设置cur
      } else {  // 索引配置项，处理其余情况
        return nullptr;  // 索引配置项，返回nullptr
      }  // 结束索引配置项的当前作用域
      if (dot == std::string::npos) break;  // 索引配置项，满足条件时结束循环
      pos = dot + 1;  // 索引配置项，计算pos
    }  // 结束循环（索引配置项）
    return cur;  // 索引配置项，返回cur
  }  // 结束find函数

  std::string asString(const std::string& def = "") const {  // 声明接口，用于索引配置项
    if (type_ == Type::kScalar) return scalar_;  // 索引配置项，满足条件则提前返回
    return def;  // 索引配置项，返回def
  }  // 结束索引配置项的当前作用域
  double asDouble(double def = 0.0) const {  // 声明接口，用于转换标量
    if (type_ != Type::kScalar) return def;  // 转换标量，满足条件则提前返回
    char* end = nullptr;  // 将end设为nullptr，用于转换标量
    const double v = std::strtod(scalar_.c_str(), &end);  // 转换标量，设置v
    return (end && *end == '\0') ? v : def;  // 转换标量，返回按条件选出的结果
  }  // 结束转换标量的当前作用域
  int asInt(int def = 0) const {  // 声明接口，用于转换标量
    if (type_ != Type::kScalar) return def;  // 转换标量，满足条件则提前返回
    char* end = nullptr;  // 将end设为nullptr，用于转换标量
    const long v = std::strtol(scalar_.c_str(), &end, 10);  // 转换标量，设置v
    return (end && *end == '\0') ? static_cast<int>(v) : def;  // 转换标量，返回按条件选出的结果
  }  // 结束转换标量的当前作用域
  bool asBool(bool def = false) const {  // 声明接口，用于转换标量
    if (type_ != Type::kScalar) return def;  // 转换标量，满足条件则提前返回
    std::string s = lower(scalar_);  // 转换标量，设置s
    if (s == "true" || s == "yes" || s == "on" || s == "1") return true;  // 转换标量，条件成立则返回是
    if (s == "false" || s == "no" || s == "off" || s == "0") return false;  // 转换标量，条件成立则返回否
    return def;  // 转换标量，返回def
  }  // 结束转换标量的当前作用域
  std::vector<double> asDoubleList() const {  // 声明接口，用于转换标量
    std::vector<double> out;  // 声明out，用于转换标量
    for (const auto& v : seq_) out.push_back(v.asDouble(0.0));  // 逐个读取seq_中的元素以转换标量
    return out;  // 转换标量，返回输出数据
  }  // 结束asDoubleList函数
  std::vector<std::string> asStringList() const {  // 声明接口，用于转换标量
    std::vector<std::string> out;  // 声明out，用于转换标量
    for (const auto& v : seq_) out.push_back(v.asString());  // 逐个读取seq_中的元素以转换标量
    return out;  // 转换标量，返回输出数据
  }  // 结束asStringList函数

  // convenience accessors on a dotted path
  double num(const std::string& path, double def) const {  // 声明接口，用于按路径读取配置
    const Yaml* n = find(path);  // 按路径读取配置，设置n
    return n ? n->asDouble(def) : def;  // 按路径读取配置，返回按条件选出的结果
  }  // 结束num函数
  int integer(const std::string& path, int def) const {  // 声明接口，用于按路径读取配置
    const Yaml* n = find(path);  // 按路径读取配置，设置n
    return n ? n->asInt(def) : def;  // 按路径读取配置，返回n ? n->asInt(def) : def
  }  // 结束integer函数
  bool flag(const std::string& path, bool def) const {  // 声明接口，用于按路径读取配置
    const Yaml* n = find(path);  // 按路径读取配置，设置n
    return n ? n->asBool(def) : def;  // 按路径读取配置，返回按条件选出的结果
  }  // 结束flag函数
  std::string str(const std::string& path, const std::string& def) const {  // 声明接口，用于按路径读取配置
    const Yaml* n = find(path);  // 按路径读取配置，设置n
    return n ? n->asString(def) : def;  // 按路径读取配置，返回按条件选出的结果
  }  // 结束str函数

  // ---------------------------------------------------------------- construction
  static Yaml makeScalar(const std::string& s) {  // 声明接口，用于构造标量节点
    Yaml y;  // 声明y，用于构造标量节点
    y.type_ = Type::kScalar;  // 构造标量节点，设置y.type_
    y.scalar_ = s;  // 构造标量节点，设置y.scalar_
    return y;  // 构造标量节点，返回y
  }  // 结束makeScalar函数

 private:  // 以下细节仅在类内部访问
  Type type_{Type::kNull};  // 声明type_，用于构造标量节点
  std::string scalar_;  // 声明scalar_，用于构造标量节点
  std::vector<std::pair<std::string, Yaml>> map_;  // 声明map_，用于构造标量节点
  std::vector<Yaml> seq_;  // 声明seq_，用于构造标量节点

  static std::string lower(std::string s) {  // 声明接口，用于清理文本
    for (auto& c : s) c = static_cast<char>(std::tolower(static_cast<unsigned char>(c)));  // 逐个读取s中的元素以清理文本
    return s;  // 清理文本，返回s
  }  // 结束lower函数
  static std::string trim(const std::string& s) {  // 声明接口，用于清理文本
    size_t a = 0, b = s.size();  // 清理文本，设置a
    while (a < b && std::isspace(static_cast<unsigned char>(s[a]))) ++a;  // 清理文本，条件成立时继续迭代
    while (b > a && std::isspace(static_cast<unsigned char>(s[b - 1]))) --b;  // 清理文本，条件成立时继续迭代
    return s.substr(a, b - a);  // 清理文本，返回s.substr(a, b - a)
  }  // 结束trim函数
  static bool blankOrComment(const std::string& line) {  // 声明接口，用于清理文本
    for (char c : line) {  // 逐个读取line中的元素以清理文本
      if (c == '#') return true;  // 清理文本，条件成立则返回是
      if (!std::isspace(static_cast<unsigned char>(c))) return false;  // 清理文本，条件成立则返回否
    }  // 结束遍历（清理文本）
    return true;  // 清理文本，返回是
  }  // 结束blankOrComment函数
  static std::string stripComment(const std::string& line) {  // 声明接口，用于识别引号外的注释
    bool in_single = false, in_double = false;  // 识别引号外的注释，设置in_single
    for (size_t i = 0; i < line.size(); ++i) {  // 识别引号外的注释，逐项遍历并更新i
      const char c = line[i];  // 识别引号外的注释，设置c
      if (c == '\'' && !in_double) in_single = !in_single;  // 识别引号外的注释，判断是否进入该分支
      else if (c == '"' && !in_single) in_double = !in_double;  // 识别引号外的注释，前一分支未命中时继续判断
      else if (c == '#' && !in_single && !in_double) {  // 识别引号外的注释，前一分支未命中时继续判断
        if (i == 0 || std::isspace(static_cast<unsigned char>(line[i - 1]))) return line.substr(0, i);  // 识别引号外的注释，满足条件则提前返回
      }  // 结束备选分支（识别引号外的注释）
    }  // 结束遍历（识别引号外的注释）
    return line;  // 识别引号外的注释，返回line
  }  // 结束stripComment函数
  static int indentOf(const std::string& line) {  // 声明接口，用于处理缩进和引号
    int n = 0;  // 将n设为0，用于处理缩进和引号
    while (n < static_cast<int>(line.size()) && line[n] == ' ') ++n;  // 处理缩进和引号，条件成立时继续迭代
    return n;  // 处理缩进和引号，返回n
  }  // 结束indentOf函数
  static std::string unquote(const std::string& s) {  // 声明接口，用于处理缩进和引号
    const std::string t = trim(s);  // 处理缩进和引号，设置t
    if (t.size() >= 2 && ((t.front() == '"' && t.back() == '"') || (t.front() == '\'' && t.back() == '\'')))  // 综合检查处理缩进和引号所依赖的条件
      return t.substr(1, t.size() - 2);  // 处理缩进和引号，返回表达式的计算结果
    return t;  // 处理缩进和引号，返回t
  }  // 结束unquote函数

  // parse a scalar token that may actually be a flow sequence / flow map
  static Yaml parseScalarToken(const std::string& token) {  // 声明接口，用于解析行内值
    const std::string t = trim(token);  // 解析行内值，设置t
    if (!t.empty() && t.front() == '[') {  // 解析行内值，判断容器是否为空
      Yaml seq;  // 声明seq，用于解析行内值
      seq.type_ = Type::kSeq;  // 解析行内值，设置seq.type_
      std::string body = t.substr(1, t.size() - 2);  // 解析行内值，计算body
      for (const auto& part : splitTop(body, ',')) {  // 逐个读取splitTop(body, ','中的元素以解析行内值
        const std::string p = trim(part);  // 解析行内值，设置p
        if (p.empty()) continue;  // 解析行内值，跳过不符合条件的当前项
        seq.seq_.push_back(parseScalarToken(p));  // 向序列末尾追加元素，用于解析行内值
      }  // 结束遍历（解析行内值）
      return seq;  // 解析行内值，返回seq
    }  // 结束条件分支（解析行内值）
    if (!t.empty() && t.front() == '{') {  // 解析行内值，判断容器是否为空
      Yaml m;  // 声明m，用于解析行内值
      m.type_ = Type::kMap;  // 解析行内值，设置m.type_
      std::string body = t.substr(1, t.size() - 2);  // 解析行内值，计算body
      for (const auto& part : splitTop(body, ',')) {  // 逐个读取splitTop(body, ','中的元素以解析行内值
        const std::string p = trim(part);  // 解析行内值，设置p
        if (p.empty()) continue;  // 解析行内值，跳过不符合条件的当前项
        const size_t c = p.find(':');  // 解析行内值，设置c
        if (c == std::string::npos) continue;  // 解析行内值，跳过不符合条件的当前项
        m.map_.emplace_back(unquote(p.substr(0, c)), parseScalarToken(p.substr(c + 1)));  // 在序列尾部构造元素，用于解析行内值
      }  // 结束遍历（解析行内值）
      return m;  // 解析行内值，返回m
    }  // 结束条件分支（解析行内值）
    return makeScalar(unquote(t));  // 解析行内值，返回makeScalar(unquote(t))
  }  // 结束parseScalarToken函数

  static std::vector<std::string> splitTop(const std::string& s, char sep) {  // 声明接口，用于仅在顶层分隔元素
    std::vector<std::string> out;  // 声明out，用于仅在顶层分隔元素
    int depth = 0;  // 将depth设为0，用于仅在顶层分隔元素
    bool in_single = false, in_double = false;  // 仅在顶层分隔元素，设置in_single
    std::string cur;  // 声明cur，用于仅在顶层分隔元素
    for (char c : s) {  // 逐个读取s中的元素以仅在顶层分隔元素
      if (c == '\'' && !in_double) in_single = !in_single;  // 仅在顶层分隔元素，判断是否进入该分支
      else if (c == '"' && !in_single) in_double = !in_double;  // 仅在顶层分隔元素，前一分支未命中时继续判断
      else if (!in_single && !in_double) {  // 仅在顶层分隔元素，前一分支未命中时继续判断
        if (c == '[' || c == '{') ++depth;  // 仅在顶层分隔元素，判断是否进入该分支
        else if (c == ']' || c == '}') --depth;  // 仅在顶层分隔元素，前一分支未命中时继续判断
      }  // 结束备选分支（仅在顶层分隔元素）
      if (c == sep && depth == 0 && !in_single && !in_double) {  // 综合检查仅在顶层分隔元素所依赖的条件
        out.push_back(cur);  // 向序列末尾追加元素，用于仅在顶层分隔元素
        cur.clear();  // 清空上次保存的内容，用于仅在顶层分隔元素
      } else {  // 仅在顶层分隔元素，处理其余情况
        cur.push_back(c);  // 向序列末尾追加元素，用于仅在顶层分隔元素
      }  // 结束仅在顶层分隔元素的当前作用域
    }  // 结束遍历（仅在顶层分隔元素）
    out.push_back(cur);  // 向序列末尾追加元素，用于仅在顶层分隔元素
    return out;  // 仅在顶层分隔元素，返回输出数据
  }  // 结束splitTop函数

  struct Line {  // 定义Line，用于仅在顶层分隔元素
    int indent;  // 声明indent，用于仅在顶层分隔元素
    std::string content;  // 声明content，用于仅在顶层分隔元素
  };  // 结束结构体定义（仅在顶层分隔元素）

  static std::vector<Line> preprocess(const std::vector<std::string>& lines) {  // 声明接口，用于预处理有效行
    std::vector<Line> out;  // 声明out，用于预处理有效行
    for (const auto& raw : lines) {  // 逐个读取lines中的元素以预处理有效行
      if (blankOrComment(raw)) continue;  // 预处理有效行，跳过不符合条件的当前项
      std::string line = stripComment(raw);  // 预处理有效行，设置line
      if (blankOrComment(line)) continue;  // 预处理有效行，跳过不符合条件的当前项
      Line l;  // 声明l，用于预处理有效行
      l.indent = indentOf(line);  // 预处理有效行，设置l.indent
      l.content = trim(line);  // 预处理有效行，设置l.content
      // drop leading "- " for sequence items, keep a marker
      out.push_back(l);  // 向序列末尾追加元素，用于预处理有效行
    }  // 结束遍历（预处理有效行）
    return out;  // 预处理有效行，返回输出数据
  }  // 结束preprocess函数

  static Yaml parseBlock(const std::vector<Line>& lines, size_t& i, int indent);  // 声明parseBlock，用于预处理有效行
};  // 结束类定义（预处理有效行）

// ------------------------------------------------------------------------- impl
inline Yaml Yaml::parseBlock(const std::vector<Line>& raw_lines, size_t& i, int indent) {  // 声明接口，用于递归解析缩进块
  Yaml out;  // 声明out，用于递归解析缩进块
  if (i >= raw_lines.size() || raw_lines[i].indent < indent) return out;  // 递归解析缩进块，满足条件则提前返回
  const bool seq = raw_lines[i].content.rfind("-", 0) == 0 &&  // 递归解析缩进块，设置seq
                   (raw_lines[i].content.size() == 1 || raw_lines[i].content[1] == ' ');  // 补充递归解析缩进块所需的参数或表达式
  if (seq) {  // 递归解析缩进块，检查seq是否成立
    out.type_ = Type::kSeq;  // 递归解析缩进块，设置out.type_
    const int ind = raw_lines[i].indent;  // 递归解析缩进块，设置ind
    while (i < raw_lines.size() && raw_lines[i].indent == ind) {  // 递归解析缩进块，条件成立时继续迭代
      std::string c = raw_lines[i].content;  // 递归解析缩进块，设置c
      if (c.rfind("-", 0) != 0) break;  // 递归解析缩进块，满足条件时结束循环
      std::string rest = trim(c.substr(1));  // 递归解析缩进块，设置rest
      if (rest.empty()) {  // 递归解析缩进块，判断容器是否为空
        ++i;  // 递归解析缩进块，递增i
        out.seq_.push_back(parseBlock(raw_lines, i, ind + 1));  // 向序列末尾追加元素，用于递归解析缩进块
      } else {  // 递归解析缩进块，处理其余情况
        // "key: value" item -> inline map, or "#text"
        const size_t colon = rest.find(':');  // 递归解析缩进块，设置colon
        const bool looks_map = colon != std::string::npos && (colon + 1 >= rest.size() || rest[colon + 1] == ' ');  // 递归解析缩进块，计算looks_map
        if (looks_map) {  // 递归解析缩进块，检查looks_map是否成立
          Yaml item;  // 声明item，用于递归解析缩进块
          item.type_ = Type::kMap;  // 递归解析缩进块，设置item.type_
          const std::string key = unquote(rest.substr(0, colon));  // 递归解析缩进块，设置key
          const std::string val = trim(rest.substr(colon + 1));  // 递归解析缩进块，计算val
          ++i;  // 递归解析缩进块，递增i
          if (!val.empty()) {  // 递归解析缩进块，判断容器是否为空
            item.map_.emplace_back(key, parseScalarToken(val));  // 在序列尾部构造元素，用于递归解析缩进块
          } else {  // 递归解析缩进块，处理其余情况
            item.map_.emplace_back(key, parseBlock(raw_lines, i, ind + 2));  // 在序列尾部构造元素，用于递归解析缩进块
          }  // 结束递归解析缩进块的当前作用域
          // remaining keys of the same item are indented deeper
          while (i < raw_lines.size() && raw_lines[i].indent > ind && raw_lines[i].content.rfind("-", 0) != 0) {  // 递归解析缩进块，条件成立时继续迭代
            const std::string& cc = raw_lines[i].content;  // 递归解析缩进块，设置cc
            const size_t c2 = cc.find(':');  // 递归解析缩进块，设置c2
            if (c2 == std::string::npos) {  // 检查是否缺少分隔符，防止错误切分文本
              ++i;  // 递归解析缩进块，递增i
              continue;  // 跳到下一次迭代（递归解析缩进块）
            }  // 结束条件分支（递归解析缩进块）
            const std::string k2 = unquote(cc.substr(0, c2));  // 递归解析缩进块，设置k2
            const std::string v2 = trim(cc.substr(c2 + 1));  // 递归解析缩进块，计算v2
            if (!v2.empty()) {  // 递归解析缩进块，判断容器是否为空
              ++i;  // 递归解析缩进块，递增i
              item.map_.emplace_back(k2, parseScalarToken(v2));  // 在序列尾部构造元素，用于递归解析缩进块
            } else {  // 递归解析缩进块，处理其余情况
              const int child_indent = raw_lines[i].indent;  // 递归解析缩进块，设置child_indent
              ++i;  // 递归解析缩进块，递增i
              item.map_.emplace_back(k2, parseBlock(raw_lines, i, child_indent + 1));  // 在序列尾部构造元素，用于递归解析缩进块
            }  // 结束递归解析缩进块的当前作用域
          }  // 结束循环（递归解析缩进块）
          out.seq_.push_back(item);  // 向序列末尾追加元素，用于递归解析缩进块
        } else {  // 递归解析缩进块，处理其余情况
          out.seq_.push_back(parseScalarToken(rest));  // 向序列末尾追加元素，用于递归解析缩进块
          ++i;  // 递归解析缩进块，递增i
        }  // 结束递归解析缩进块的当前作用域
      }  // 结束递归解析缩进块的当前作用域
    }  // 结束循环（递归解析缩进块）
    return out;  // 递归解析缩进块，返回输出数据
  }  // 结束条件分支（递归解析缩进块）

  out.type_ = Type::kMap;  // 递归解析缩进块，设置out.type_
  const int ind = raw_lines[i].indent;  // 递归解析缩进块，设置ind
  while (i < raw_lines.size() && raw_lines[i].indent == ind) {  // 递归解析缩进块，条件成立时继续迭代
    const std::string& c = raw_lines[i].content;  // 递归解析缩进块，设置c
    const size_t colon = c.find(':');  // 递归解析缩进块，设置colon
    if (colon == std::string::npos) {  // 检查是否缺少分隔符，防止错误切分文本
      ++i;  // 递归解析缩进块，递增i
      continue;  // 跳到下一次迭代（递归解析缩进块）
    }  // 结束条件分支（递归解析缩进块）
    const std::string key = unquote(c.substr(0, colon));  // 递归解析缩进块，设置key
    const std::string val = trim(c.substr(colon + 1));  // 递归解析缩进块，计算val
    if (val.empty()) {  // 递归解析缩进块，判断容器是否为空
      ++i;  // 递归解析缩进块，递增i
      if (i < raw_lines.size() && raw_lines[i].indent > ind) {  // 综合检查递归解析缩进块所依赖的条件
        out.map_.emplace_back(key, parseBlock(raw_lines, i, raw_lines[i].indent));  // 在序列尾部构造元素，用于递归解析缩进块
      } else {  // 递归解析缩进块，处理其余情况
        out.map_.emplace_back(key, Yaml{});  // 在序列尾部构造元素，用于递归解析缩进块
      }  // 结束递归解析缩进块的当前作用域
    } else {  // 递归解析缩进块，处理其余情况
      ++i;  // 递归解析缩进块，递增i
      out.map_.emplace_back(key, parseScalarToken(val));  // 在序列尾部构造元素，用于递归解析缩进块
    }  // 结束递归解析缩进块的当前作用域
  }  // 结束循环（递归解析缩进块）
  return out;  // 递归解析缩进块，返回输出数据
}  // 结束parseBlock函数

}  // namespace tnav  // 结束命名空间
