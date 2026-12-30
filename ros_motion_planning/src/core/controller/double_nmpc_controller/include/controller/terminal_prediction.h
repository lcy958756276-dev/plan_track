#pragma once

#include <cmath>
#include "controller/terminal_scale.h"

namespace rmp { namespace controller { namespace v5 {

// Vehicle state and commanded velocities are distinct, as in v21_apf_guard.m.
struct State { double x, y, yaw, v, w; };
struct Input { double v, w; };

inline double wrap(double angle) {
  return std::atan2(std::sin(angle), std::cos(angle));
}

// vehicleStepWithModel: preserve the 0.16 s grid even for a partial plan stage.
inline State propagate(State x, Input u, double duration) {
  constexpr double dt = 0.16;
  while (duration > 1e-10) {
    const double h = duration >= dt - 1e-10 ? dt : duration;
    const double v = x.v + h * (u.v - x.v) / 0.70;
    const double w = x.w + h * (u.w - x.w) / 0.62;
    const double travel = 0.5 * h * (x.v + v);
    const double turn = 0.5 * h * (x.w + w);
    x.x += travel * std::cos(x.yaw + 0.5 * turn);
    x.y += travel * std::sin(x.yaw + 0.5 * turn);
    x.yaw = wrap(x.yaw + turn);
    x.v = v;
    x.w = w;
    if (h == dt && std::abs(u.v) <= 1e-10 && std::abs(u.w) <= 1e-10 &&
        std::abs(v) <= 0.03 && std::abs(w) <= 0.05) {
      x.v = x.w = 0.0;
    }
    duration -= h;
  }
  return x;
}

inline double eta(const State& x, const State& r, double alpha) {
  const double dx = x.x - r.x, dy = x.y - r.y;
  const double c = std::cos(r.yaw), s = std::sin(r.yaw);
  return terminalEta(c * dx + s * dy, -s * dx + c * dy, wrap(x.yaw - r.yaw),
                     x.v - r.v, x.w - r.w, alpha);
}

constexpr double acceptanceLimit = 1.0 + 0.008;

}}}  // namespace rmp::controller::v5
