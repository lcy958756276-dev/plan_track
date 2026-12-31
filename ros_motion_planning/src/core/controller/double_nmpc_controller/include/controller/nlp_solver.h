#pragma once

#include <nlopt.h>
#include <algorithm>
#include <cmath>
#include <memory>
#include <vector>

namespace rmp { namespace controller { namespace nlp {

struct Value { double cost; double violation; };

// One shared evaluation for the objective and the scalar inequality g <= 0.
// The caller retains the best independently validated feasible iterate, since
// the solver can run out of time during an infeasible trial.
template<class Evaluate>
struct Callback {
  Evaluate& evaluate;
  nlopt_opt opt;
  std::vector<double> last;
  Value value{1e12, 1e6};
  bool failed = false;

  Value at(unsigned n, const double* x) {
    if (last.size() == n && std::equal(last.begin(), last.end(), x)) return value;
    try {
      last.assign(x, x+n);
      value = evaluate(x);
      if (!std::isfinite(value.cost) || !std::isfinite(value.violation)) value = {1e12, 1e6};
    } catch (...) {
      failed = true;
      nlopt_force_stop(opt);
      value = {1e12, 1e6};
    }
    return value;
  }
  static double objective(unsigned n, const double* x, double*, void* data) {
    return static_cast<Callback*>(data)->at(n, x).cost;
  }
  static double constraint(unsigned n, const double* x, double*, void* data) {
    return static_cast<Callback*>(data)->at(n, x).violation;
  }
};

template<class Evaluate>
inline int minimize(std::vector<double> seed, const std::vector<double>& steps,
                    int evaluations, double seconds, Evaluate evaluate) {
  using Context = Callback<Evaluate>;
  std::unique_ptr<nlopt_opt_s, decltype(&nlopt_destroy)> owner(
      nlopt_create(NLOPT_LN_COBYLA, static_cast<unsigned>(seed.size())), nlopt_destroy);
  auto opt = owner.get();
  if (!opt || seed.size() != steps.size()) return NLOPT_FAILURE;
  Context ctx{evaluate, opt, {}};
  if (nlopt_set_min_objective(opt, Context::objective, &ctx) < 0 ||
      nlopt_add_inequality_constraint(opt, Context::constraint, &ctx, 0.0) < 0 ||
      nlopt_set_initial_step(opt, steps.data()) < 0 ||
      nlopt_set_maxeval(opt, evaluations) < 0 || nlopt_set_maxtime(opt, seconds) < 0 ||
      nlopt_set_xtol_abs1(opt, 1e-5) < 0 || nlopt_set_stopval(opt, 1e-14) < 0)
    return NLOPT_FAILURE;
  double cost = 0;
  const int status = nlopt_optimize(opt, seed.data(), &cost);
  return ctx.failed ? NLOPT_FAILURE : status;
}

inline bool usable(int status) { return status > 0 || status == NLOPT_ROUNDOFF_LIMITED; }

}}}
