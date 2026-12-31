#pragma once

#include <cmath>
#include <array>
#include <limits>
#include "controller/nlp_solver.h"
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
  int solver_status = 0;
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

// Optimize all three command pairs. Project onto the drive constraints and
// give COBYLA the unrelaxed terminal inequality. Recheck safety independently.
template<class Project, class Safe>
inline Solution solve(const State& x, const Nodes& ref, double alpha, Input previous,
                      Project project, Safe safe) {
  Solution best;
  std::vector<double> seed, steps;
  Input last = previous;
  for (std::size_t i = 0; i < 3; ++i) {
    auto u = ref[i].input;
    if (!project(i, last, u)) u = last;
    seed.insert(seed.end(), {u.v, u.w});
    steps.insert(steps.end(), {0.015, 0.06});
    last = u;
  }
  const Input nominal_first{seed[0], seed[1]};
  const int status = nlp::minimize(seed, steps, 100, 0.005, [&](const double* z) {
    Sequence u{};
    for (std::size_t i = 0; i < u.size(); ++i) {
      u[i] = {z[2*i], z[2*i+1]};
      if (!project(i, i ? u[i-1] : previous, u[i])) return nlp::Value{1e9, 1e4};
    }
    auto trial = evaluate(x, u, ref, alpha);
    // The first move is issued faster than the prediction grid. Penalize
    // alternating corrections away from its reachable nominal input.
    trial.cost += 2.0*square(u[0].v - nominal_first.v) +
                  0.5*square(u[0].w - nominal_first.w);
    if (!std::isfinite(trial.cost) || !std::isfinite(trial.terminal_eta))
      return nlp::Value{1e9, 1e4};
    if (trial.terminal_eta <= acceptanceLimit && !safe(trial))
      return nlp::Value{trial.cost + 1000.0, 10.0};
    if (better(trial, best)) best = trial;
    return nlp::Value{trial.cost, trial.terminal_eta - 1.0};
  });
  best.solver_status = status;
  best.valid = nlp::usable(status) && best.terminal_eta <= acceptanceLimit;
  return best;
}

}}}  // namespace rmp::controller::v5
