#pragma once

#include <algorithm>
#include <cmath>

namespace rmp { namespace controller {

// Position projection of e^T P e <= alpha^2, using the rounded V5 P in
// v21_apf_guard.m. Eliminate v and omega, then heading, by Schur complement.
// The resulting 2D position matrix is diagonal. No corner offset is added.
inline double terminalAlpha(double tightening_m) {
  constexpr double longitudinal = 0.2491 - 0.1358 * 0.1358 / 0.1842;
  constexpr double coupling = 0.1800 - 0.0854 * 0.0790 / 0.0560;
  constexpr double heading = 0.1578 - 0.0790 * 0.0790 / 0.0560;
  constexpr double lateral = 0.3530 - 0.0854 * 0.0854 / 0.0560 -
                             coupling * coupling / heading;
  static_assert(longitudinal > 0 && lateral > 0 && heading > 0, "Invalid V5 projection");
  return tightening_m * std::sqrt(std::min(longitudinal, lateral));
}

// Rounded V5 quadratic form in the reference frame, using predicted state errors.
inline double terminalEta(double longitudinal, double lateral, double heading,
                          double dv, double dw, double alpha) {
  const double q = 0.2491 * longitudinal * longitudinal + 0.3530 * lateral * lateral +
      0.1578 * heading * heading + 0.1842 * dv * dv + 0.0560 * dw * dw +
      2.0 * (0.1358 * longitudinal * dv + 0.1800 * lateral * heading +
             0.0854 * lateral * dw + 0.0790 * heading * dw);
  return q / (alpha * alpha);
}

struct TerminalScale {
  double alpha;
  double base_margin_m;
  double max_margin_m;
};

inline TerminalScale makeTerminalScale(double d, bool dynamic, double fixed_safe = 0.02) {
  const double base = d + fixed_safe;
  // Online padding never changes the terminal set.
  constexpr double max_extra_m = 0.04;
  return {terminalAlpha(d), base, dynamic ? base + max_extra_m : base};
}

inline double headingSpeedScale(bool enabled, double error_rad) {
  return enabled ? std::max(0.15, 1.0 - std::abs(error_rad) / 1.2) : 1.0;
}

}}  // namespace rmp::controller
