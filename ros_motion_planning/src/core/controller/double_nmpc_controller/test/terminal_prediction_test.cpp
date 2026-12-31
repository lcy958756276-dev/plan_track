#include "controller/terminal_prediction.h"
#include "controller/body_clearance.h"
#include <cstdio>

using namespace rmp::controller;
using namespace rmp::controller::v5;

#define CHECK(x) do { if (!(x)) { std::fprintf(stderr, "Failed line %d: %s\n", __LINE__, #x); return 1; } } while (0)

int main() {
  const auto fixed = makeTerminalScale(0.10, false, 0.02);
  CHECK(std::abs(fixed.base_margin_m - 0.12) < 1e-12);
  CHECK(fixed.max_margin_m == fixed.base_margin_m);
  CHECK(fixed.alpha == terminalAlpha(0.10));
  CHECK(makeTerminalScale(0.10, true, 0.0).alpha == fixed.alpha);
  const BodyFootprint body(0.0);
  constexpr double h = 0.025;
  CHECK(std::abs(body.gap(0,0.295,h)-0.12) < 1e-12);
  CHECK(body.gap(0,0.294,h) < fixed.base_margin_m);
  CHECK(body.gap(0,0.296,h) > fixed.base_margin_m);
  CHECK(body.gap(0.31,0,h) == 0.0);
  // Nine centimetres along both axes clears the corner by 12.73 cm.
  CHECK(std::abs(body.gap(0.415,0.265,h)-std::hypot(0.09,0.09)) < 1e-12);
  CHECK(body.gap(0.415,0.265,h) > fixed.base_margin_m);
  CHECK(body.gap(-0.405,-0.255,h) < fixed.base_margin_m);
  const BodyFootprint rotated(std::atan(1.0));
  CHECK(rotated.gap(0.20,0.20,h) == 0.0);
  CHECK(std::abs(rotated.gap(0.30,0.30,h)-(0.275*std::sqrt(2.0)-0.30)) < 1e-12);

  const double alpha = terminalAlpha(0.02);
  const State start{1, -0.7, 3.12, 0.11, 0.1};
  // Independent direct calculation with the full rounded V5 matrix.
  State x = start;
  for (Input u : {Input{0.32, 0.6}, Input{0.21, 0.3}, Input{0.04, -0.1}})
    x = propagate(x, u, 0.16);
  CHECK(std::abs(x.x - 0.9275738886992538) < 1e-12);
  CHECK(std::abs(x.y + 0.701906872802635) < 1e-12);
  CHECK(std::abs(x.yaw + 3.066348007323925) < 1e-12);
  CHECK(std::abs(x.v - 0.14019755102040815) < 1e-12);
  CHECK(std::abs(x.w - 0.15770870397099795) < 1e-12);
  CHECK(std::abs(eta(x, {1,-0.7,3.1,0.1,0.05}, alpha) - 127.90407764939279) < 1e-9);
  const State slow{0,0,0,0.02,0.04};
  CHECK(propagate(slow, {}, 0.16).v == 0);
  CHECK(propagate(slow, {}, 0.05).v > 0);

  // The next input applies exactly at a cached plan boundary.
  struct Stage { Input control; };
  const Input a{0.3, 0.2}, b{0.2, -0.1};
  const std::array<Stage, 2> stages{{{a}, {b}}};
  const auto boundary = sample(start, stages, 0.48, 0.48);
  CHECK(boundary.input.w == b.w);
  CHECK(eta(boundary.state, propagate(start, a, 0.48), alpha) < 1e-20);
  CHECK(eta(sample(start, stages, 0.48, 0.53).state,
            propagate(boundary.state, b, 0.05), alpha) < 1e-20);

  // The next RMPC retains the old second stage over the entire overlap.
  const std::array<Stage, 2> shifted_plan{{{b}, {a}}};
  for (int j = 0; j <= 3; ++j) {
    const auto old_ref = sample(start, stages, 0.48, 0.48 + j*step);
    const auto new_ref = sample(boundary.state, shifted_plan, 0.48, j*step);
    CHECK(eta(old_ref.state, new_ref.state, alpha) < 1e-20);
    if (j < 3) CHECK(old_ref.input.v == new_ref.input.v);
  }

  // A feasible reference with six distinct components must not be collapsed
  // into a repeated first input. Its terminal speed differs from the command.
  Nodes ref{};
  ref[0] = {start, {0.15, 0.12}};
  ref[1].input = {0.18, -0.03};
  ref[2].input = {0.16, -0.09};
  for (int i = 0; i < 3; ++i)
    ref[i+1].state = propagate(ref[i].state, ref[i].input, step);
  const auto free = [](std::size_t, Input, Input&) { return true; };
  const auto clear = [](const Solution&) { return true; };
  const auto exact = solve(start, ref, alpha, {}, free, clear);
  CHECK(exact.valid && exact.terminal_eta < 1e-20);
  CHECK(std::abs(exact.states[2].v - exact.u[2].v) > 1e-4);
  for (int i = 0; i < 3; ++i) {
    CHECK(exact.u[i].v == ref[i].input.v && exact.u[i].w == ref[i].input.w);
  }
  CHECK(!solve(start, ref, alpha, {}, free, [](const Solution&) { return false; }).valid);

  // Even a perfect reference seed must obey projection of the first command.
  const auto limited = [](std::size_t i, Input last, Input& u) {
    const double dv = i == 0 ? 0.0125 : 0.04;
    u.v = std::max(0.0, std::min(last.v+dv, u.v));
    u.w = 0;
    return true;
  };
  Nodes straight{};
  for (int i = 0; i < 3; ++i) {
    straight[i].input = {0.42,0};
    straight[i+1].state = propagate(straight[i].state, straight[i].input, step);
  }
  const auto impossible = solve({}, straight, alpha, {}, limited, clear);
  CHECK(!impossible.valid && impossible.terminal_eta > acceptanceLimit);
  for (int i = 0; i < 3; ++i) {
    straight[i].input = {0.04,0};
    straight[i+1].state = propagate(straight[i].state, straight[i].input, step);
  }
  const auto ramp = solve({}, straight, alpha, {}, limited, clear);
  CHECK(ramp.valid && ramp.terminal_eta <= 1.0);
  CHECK(ramp.u[0].v <= 0.0125 && ramp.u[1].v > ramp.u[0].v);
  CHECK(std::abs(evaluate({}, ramp.u, straight, alpha).terminal_eta-ramp.terminal_eta) < 1e-12);

  // Exercise the nonlinear solve with a displaced terminal target.
  auto shifted = start;
  shifted.x += 0.01;
  shifted.yaw += 0.02;
  const auto corrected = solve(shifted, ref, alpha, {}, free, clear);
  CHECK(corrected.valid && corrected.cost < evaluate(shifted, exact.u, ref, alpha).cost);
  CHECK(acceptanceLimit == 1.008);
  CHECK(corrected.solver_status != 0);
  // Test the 12-variable callback and constraint with a known feasible minimum.
  int calls = 0;
  double minimum = 1e6;
  const int status = nlp::minimize(std::vector<double>(12, 0.0),
      std::vector<double>(12, 0.1), 400, 0.5, [&](const double* z) {
        ++calls;
        double cost = 0;
        for (int i = 0; i < 12; ++i) cost += square(z[i] - 0.01*(i+1));
        if (z[0] <= 0.0050001) minimum = std::min(minimum, cost);
        return nlp::Value{cost, z[0] - 0.005};
      });
  CHECK(nlp::usable(status) && calls > 12 && minimum < 0.0001);
  return 0;
}
