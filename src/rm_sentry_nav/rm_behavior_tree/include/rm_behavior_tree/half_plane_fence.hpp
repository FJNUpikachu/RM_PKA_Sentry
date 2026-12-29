// Copyright 2027 Sentry_2027
// 半平面电子围栏：用于限制追击/探查目标点不越过指定分界线（如 RMUL 中线，禁止进入敌方补给区半场）。
//
// 端口字符串格式："x0;y0;nx;ny[;margin]"
//   - (x0, y0)：分界线上任意一点（map 坐标系）
//   - (nx, ny)：分界线法向量，指向「允许活动」的一侧（无需归一化）
//   - margin  ：额外安全余量 (m)，允许区域为 dot(p - p0, n_hat) >= margin，缺省 0
// 空字符串 / "none" / "off" / "false" 表示关闭围栏。

#ifndef RM_BEHAVIOR_TREE__HALF_PLANE_FENCE_HPP_
#define RM_BEHAVIOR_TREE__HALF_PLANE_FENCE_HPP_

#include <algorithm>
#include <cctype>
#include <cmath>
#include <sstream>
#include <string>
#include <vector>

#include "geometry_msgs/msg/point.hpp"

namespace rm_behavior_tree
{

struct HalfPlaneFence
{
  bool enabled = false;
  double x0 = 0.0;
  double y0 = 0.0;
  double nx = 0.0;  // unit normal pointing to allowed side
  double ny = 0.0;
  double margin = 0.0;

  static HalfPlaneFence parse(const std::string & raw)
  {
    HalfPlaneFence f;
    std::string s;
    s.reserve(raw.size());
    for (char c : raw) {
      if (!std::isspace(static_cast<unsigned char>(c))) {
        s.push_back(static_cast<char>(std::tolower(static_cast<unsigned char>(c))));
      }
    }
    if (s.empty() || s == "none" || s == "off" || s == "false" || s == "disable") {
      return f;
    }
    std::vector<double> v;
    std::stringstream ss(s);
    std::string tok;
    while (std::getline(ss, tok, ';')) {
      if (tok.empty()) {
        continue;
      }
      try {
        v.push_back(std::stod(tok));
      } catch (...) {
        return HalfPlaneFence{};
      }
    }
    if (v.size() < 4) {
      return f;
    }
    const double n = std::hypot(v[2], v[3]);
    if (n < 1e-6) {
      return f;
    }
    f.enabled = true;
    f.x0 = v[0];
    f.y0 = v[1];
    f.nx = v[2] / n;
    f.ny = v[3] / n;
    f.margin = v.size() >= 5 ? std::max(0.0, v[4]) : 0.0;
    return f;
  }

  // 相对于「分界线 + margin」的有符号距离；>= 0 表示位于允许区域内
  double signedDistance(const geometry_msgs::msg::Point & p) const
  {
    return (p.x - x0) * nx + (p.y - y0) * ny - margin;
  }

  bool contains(const geometry_msgs::msg::Point & p) const
  {
    return !enabled || signedDistance(p) >= -1e-6;
  }

  // 将越界点沿法向投影回允许区域边界（未启用或已在区域内则原样返回）
  geometry_msgs::msg::Point clampInto(const geometry_msgs::msg::Point & p) const
  {
    if (!enabled) {
      return p;
    }
    const double d = signedDistance(p);
    if (d >= 0.0) {
      return p;
    }
    geometry_msgs::msg::Point q = p;
    q.x -= d * nx;
    q.y -= d * ny;
    return q;
  }

  // 生成分界线（含 margin 偏移）上以 center 投影点为中点、总长 length 的两个端点，用于 RViz 可视化
  void boundarySegment(
    const geometry_msgs::msg::Point & center, double length, geometry_msgs::msg::Point & a,
    geometry_msgs::msg::Point & b) const
  {
    geometry_msgs::msg::Point c = center;
    const double d = signedDistance(center);
    c.x -= d * nx;
    c.y -= d * ny;
    const double tx = -ny;
    const double ty = nx;
    a = c;
    b = c;
    a.x += tx * 0.5 * length;
    a.y += ty * 0.5 * length;
    b.x -= tx * 0.5 * length;
    b.y -= ty * 0.5 * length;
  }
};

}  // namespace rm_behavior_tree

#endif  // RM_BEHAVIOR_TREE__HALF_PLANE_FENCE_HPP_
