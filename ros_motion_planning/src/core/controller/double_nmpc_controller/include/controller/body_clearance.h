#pragma once

#include <algorithm>
#include <cmath>

namespace rmp { namespace controller {

// True rectangular footprint in metres. A cell is a closed square, not a point.
struct BodyFootprint {
  static constexpr double length_half = 0.30;
  static constexpr double width_half = 0.15;
  const double c, s, ex, ey;

  explicit BodyFootprint(double yaw)
      : c(std::cos(yaw)), s(std::sin(yaw)),
        ex(std::abs(c)*length_half + std::abs(s)*width_half),
        ey(std::abs(s)*length_half + std::abs(c)*width_half) {}

  static double pointGap(double x, double y, double a, double b) {
    return std::hypot(std::max(std::abs(x)-a, 0.0), std::max(std::abs(y)-b, 0.0));
  }

  // dx,dy are cell-centre offsets in map axes. h is half a cell.
  double gap(double dx, double dy, double h) const {
    const double span = h*(std::abs(c)+std::abs(s));
    if (std::abs(dx) <= ex+h && std::abs(dy) <= ey+h &&
        std::abs(c*dx+s*dy) <= length_half+span &&
        std::abs(-s*dx+c*dy) <= width_half+span) return 0.0;

    // Disjoint rectangles have a closest pair containing at least one vertex.
    double best = std::hypot(dx,dy);
    for (double i : {-1.0,1.0}) {
      for (double j : {-1.0,1.0}) {
        const double bx = i*length_half, by = j*width_half;
        best = std::min(best, pointGap(dx-c*bx+s*by, dy-s*bx-c*by, h, h));
        const double x = dx+i*h, y = dy+j*h;
        best = std::min(best, pointGap(c*x+s*y, -s*x+c*y, length_half, width_half));
      }
    }
    return best;
  }
};

}}  // namespace rmp::controller
