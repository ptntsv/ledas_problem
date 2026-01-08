#pragma once
#include <array>
#include <iostream>
#include <optional>
#include <sstream>
#include <string>

const double EPS = 1e-9;

struct Vector3D {
  double x, y, z;
  bool is_inf;
  bool is_zero() const {
    return std::abs(x) < EPS && std::abs(y) < EPS && std::abs(z) < EPS;
  }
  Vector3D abs() const {
    return Vector3D(std::abs(x), std::abs(y), std::abs(z));
  }
  std::array<double, 2> projectXY() const { return {x, y}; }
  std::array<double, 2> projectXZ() const { return {x, z}; }
  std::array<double, 2> projectYZ() const { return {y, z}; }
  Vector3D(double x, double y, double z, bool is_inf = false)
      : x(x), y(y), z(z), is_inf(is_inf) {}
  Vector3D(const std::string &str) {
    std::stringstream ss{str};
    std::string tmp;
    std::getline(ss, tmp, ' ');
    x = std::stod(tmp);
    std::getline(ss, tmp, ' ');
    y = std::stod(tmp);
    std::getline(ss, tmp, ' ');
    z = std::stod(tmp);
  }
  Vector3D() = default;
  Vector3D operator-(const Vector3D &that) const {
    return {x - that.x, y - that.y, z - that.z};
  }
  Vector3D operator+(const Vector3D &that) const {
    return {x + that.x, y + that.y, z + that.z};
  }
  Vector3D operator*(double t) const { return {t * x, t * y, t * z}; }
  bool operator==(const Vector3D &that) const {
    return std::abs(x - that.x) < EPS && std::abs(y - that.y) < EPS &&
           std::abs(z - that.z) < EPS;
  }
  friend std::ostream &operator<<(std::ostream &os, const Vector3D &p) {
    if (p.is_inf) {
      os << "inf";
      return os;
    }
    os << "(" << std::to_string(p.x) << ", " << std::to_string(p.y) << ", "
       << std::to_string(p.z) << ")";
    return os;
  }
};

inline double det2(double a, double b, double c, double d) {
  return a * d - b * c;
}
inline Vector3D cross(const Vector3D &v1, const Vector3D &v2) {
  return {det2(v1.y, v1.z, v2.y, v2.z), -det2(v1.x, v1.z, v2.x, v2.z),
          det2(v1.x, v1.y, v2.x, v2.y)};
}
inline double dot(const Vector3D &v1, const Vector3D &v2) {
  return v1.x * v2.x + v1.y * v2.y + v1.z * v2.z;
}
inline double triple(const Vector3D &v1, const Vector3D &v2,
                     const Vector3D &v3) {
  return dot(v1, cross(v2, v3));
}

using Point = Vector3D;

struct Segment3D {
  Point start, end;
  bool contains2d(const Point &p) const {
    if (dir().is_zero()) // if segment is a point
      return p == start;
    // Does point lie on the line?
    if (!cross(p - start, dir()).is_zero()) {
      return false;
    }
    double t;
    if (std::abs(dir().x) > EPS) {
      t = (p.x - start.x) / dir().x;
    } else if (std::abs(dir().y) > EPS) {
      t = (p.y - start.y) / dir().y;
    } else {
      t = (p.z - start.z) / dir().z;
    }
    return -EPS <= t && t <= 1;
  }
  Vector3D dir() const { return end - start; }
  Point point(double t) const { return start + dir() * t; }
  Segment3D(const Point &start, const Point &end) : start(start), end(end) {}
  Segment3D(const std::string &start_str, const std::string &end_str)
      : start(start_str), end(end_str) {}
  bool operator==(const Segment3D &that) const {
    return (start - that.start).is_zero() && (end - that.end).is_zero();
  }
};

inline bool coplanar(const Segment3D &s1, const Segment3D &s2) {
  auto v1 = s1.dir();
  auto v2 = s2.dir();
  auto v3 = s1.start - s2.start;
  return std::abs(triple(v1, v2, v3)) < EPS;
}

/**
 * @brief Finds an intersection point between two line segments in 3D space.
 * @param s1 The first segment.
 * @param s2 The second segment.
 * @return std::nullopt if segments are skew, point(that marked as infinity) if
 * segments are coplanar and parallel, intersection point otherwise.
 *
 */
std::optional<Point> Intersect(const Segment3D &s1, const Segment3D &s2) {
  if (!coplanar(s1, s2)) { // skew
    return std::nullopt;
  }
  // segments are two dots
  if (s1.dir().is_zero() && s2.dir().is_zero())
    return s1 == s2 ? std::make_optional(s1.start) : std::nullopt;
  // dot + segment
  if (s1.dir().is_zero())
    return s2.contains2d(s1.start) ? std::make_optional(s1.start)
                                   : std::nullopt;
  // segment + dot
  if (s2.dir().is_zero())
    return s1.contains2d(s2.start) ? std::make_optional(s2.start)
                                   : std::nullopt;

  auto n = cross(s1.dir(), s2.dir()).abs();
  // are they parallel?
  if (n.is_zero())
    return Point(0, 0, 0, true); // return inf

  // once we are sure that segments lie in the same plane
  // we can project these segments on XY, YZ or XZ
  // (depends on slope) and solve 2d segment intersection problem
  std::array<double, 2> p1, p2, q1, q2;
  // dropping z coordinate
  if (n.z >= n.x && n.z >= n.y) {
    p1 = s1.start.projectXY();
    p2 = s1.end.projectXY();
    q1 = s2.start.projectXY();
    q2 = s2.end.projectXY();
  } else if (n.x >= n.z && n.x >= n.y) {
    p1 = s1.start.projectYZ();
    p2 = s1.end.projectYZ();
    q1 = s2.start.projectYZ();
    q2 = s2.end.projectYZ();
  } else {
    p1 = s1.start.projectXZ();
    p2 = s1.end.projectXZ();
    q1 = s2.start.projectXZ();
    q2 = s2.end.projectXZ();
  }
  // p1.x + s*(p2.x-p1.x) = q1.x + t*(q2.x-q1.x)
  // p1.y + s*(p2.y-p1.y) = q1.y + t*(q2.y-q1.y)
  auto denom =
      (p2[0] - p1[0]) * (q2[1] - q1[1]) - (p2[1] - p1[1]) * (q2[0] - q1[0]);
  auto s =
      ((q1[0] - p1[0]) * (q2[1] - q1[1]) - (q1[1] - p1[1]) * (q2[0] - q1[0])) /
      denom;
  auto t =
      ((q1[0] - p1[0]) * (p2[1] - p1[1]) - (q1[1] - p1[1]) * (p2[0] - p1[0])) /
      denom;
  // 0 <= s <= 1, 0 <= t <= 1
  if (-EPS <= s && s <= 1 + EPS && -EPS <= t && t <= 1 + EPS) {
    return s1.point(s);
  }
  return std::nullopt;
}
