#pragma once

#include <cmath>
#include <array>
#include <limits>
#include "controller/terminal_scale.h"

namespace rmp { namespace controller { namespace v5 {

// Vehicle state and commanded velocities are distinct, as in v21_apf_guard.m.
struct State { double x, y, yaw, v, w; };
struct Input { double v, w; };
struct Reference { State state; Input input; };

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

// Build each reference from its original stage boundary. Starting a fresh
// integration at plan age would split an Euler step and change the reference.
template<class Stages>
inline Reference sample(State x, const Stages& stages, double period, double time) {
  for (std::size_t i = 0; i < stages.size(); ++i) {
    const auto& u = stages[i].control;
    const Input input{u.v, u.w};
    if (time < period - 1e-10)
      return {propagate(x, input, std::min(period, time)), input};
    x = propagate(x, input, period);
    time -= period;
  }
  return {propagate(x, {}, time), {0.0, 0.0}};
}

inline double eta(const State& x, const State& r, double alpha) {
  const double dx = x.x - r.x, dy = x.y - r.y;
  const double c = std::cos(r.yaw), s = std::sin(r.yaw);
  return terminalEta(c * dx + s * dy, -s * dx + c * dy, wrap(x.yaw - r.yaw),
                     x.v - r.v, x.w - r.w, alpha);
}

inline bool inProofDomain(const State& r, Input u) {
  constexpr double tol = 1e-9;
  return r.v >= 0.01-tol && r.v <= 0.42+tol && std::abs(r.w) <= 0.70+tol &&
         u.v-r.v >= -0.08-tol && u.v-r.v <= 0.03+tol && std::abs(u.w-r.w) <= 0.25+tol;
}

constexpr double step = 0.16;
constexpr double acceptanceLimit = 1.008;
using Sequence = std::array<Input, 3>;
using Nodes = std::array<Reference, 4>;

struct Solution {
  Sequence u{};
  std::array<State, 3> states{};
  double cost = std::numeric_limits<double>::infinity();
  double terminal_eta = std::numeric_limits<double>::infinity();
  bool valid = false;
};

inline double square(double x) { return x*x; }

// Interval i starts with ref[i].input and ends at ref[i+1].state.
inline Solution evaluate(State x, const Sequence& u, const Nodes& ref, double alpha) {
  Solution s;
  s.u = u;
  s.cost = 0;
  for (std::size_t i = 0; i < u.size(); ++i) {
    const auto& r = ref[i+1].state;
    x = propagate(x, u[i], step);
    s.states[i] = x;
    const double scale = i + 1 == u.size() ? 3.0 : 1.0;
    s.cost += scale * (22.0 * (square(x.x-r.x) + square(x.y-r.y)) +
                       8.0 * square(wrap(x.yaw-r.yaw)) + 4.0 * square(x.v-r.v) +
                       1.5 * square(x.w-r.w) + 0.03 * square(u[i].v-ref[i].input.v) +
                       0.06 * square(u[i].w-ref[i].input.w));
  }
  s.terminal_eta = eta(x, ref.back().state, alpha);
  if (inProofDomain(ref.back().state, ref.back().input)) s.cost += s.terminal_eta;
  return s;
}

// Feasibility first, then minimize tracking cost inside the ellipsoid.
// Infeasible iterates guide the search but can never be returned as valid.
inline bool better(const Solution& a, const Solution& b) {
  if (a.terminal_eta > 1.0 || b.terminal_eta > 1.0)
    return a.terminal_eta < b.terminal_eta;
  return a.cost < b.cost;
}

// Bounded direct search over all six variables. Reproject the whole sequence
// after every move because each slew constraint depends on the preceding input.
template<class Project, class Safe>
inline Solution solve(const State& x, const Nodes& ref, double alpha, Input previous,
                      Project project, Safe safe) {
  Solution best;
  auto consider = [&](Sequence u) {
    for (std::size_t i = 0; i < u.size(); ++i) {
      if (!project(i, i ? u[i-1] : previous, u[i])) return;
    }
    auto trial = evaluate(x, u, ref, alpha);
    if (!std::isfinite(trial.cost) || !std::isfinite(trial.terminal_eta) ||
        !better(trial, best)) return;
    if (trial.terminal_eta <= acceptanceLimit && !safe(trial)) return;
    best = trial;
  };
  consider({{ref[0].input, ref[1].input, ref[2].input}});
  if (best.cost > 1e-16) {
    consider({{previous, previous, previous}});
    consider(Sequence{});
  }
  for (double radius = 1.0; radius >= 1.0/1024.0 && best.cost > 1e-16; radius *= 0.5) {
    for (std::size_t i = 0; i < best.u.size(); ++i) {
      for (int axis = 0; axis < 2; ++axis) {
        for (double sign : {-1.0, 1.0}) {
          auto trial = best.u;
          if (axis == 0) trial[i].v += sign * radius * 0.22;
          else trial[i].w += sign * radius * 0.50;
          consider(trial);
        }
      }
    }
  }
  best.valid = best.terminal_eta <= acceptanceLimit;
  return best;
}

}}}  // namespace rmp::controller::v5
