// Time-optimal path parametrisation core (task 2026-12-03 step 5e, planning-2s step 3,
// second kernel; user decision 2026-12-05 "这两条都做").
//
// Line-by-line port of workbench/single_carton/loaded_merge.py _topp(), which
// lin_retiming.retime() also equals when its TCP column is appended (Q1 = 1,
// Q2 = 0, vmax = the TCP velocity, amax = the TCP acceleration) and its
// rotation bound is passed as xcap. Same operands and operation order in every
// floating-point expression (backward pass, forward pass, the pairwise speed
// bound, the cumulative time), Python's builtin min/max tie rules, numpy's
// elementwise rules; no fused multiply-add (compile with -ffp-contract=off).
// The result is bitwise identical to the Python reference for identical inputs
// (tests/test_software_gap_20261203.py, tools/check_native_kernels.py).
// Header only, no ROS/MoveIt: the in-process candidate loop and the ctypes C
// API (kernels_capi.cpp) include this one implementation.
#pragma once
#include <cmath>
#include <limits>
#include <vector>

namespace m710 {

enum ToppStatus { TOPP_OK = 0, TOPP_UNBOUNDED_SPEED = 2, TOPP_STALLED = 3 };

// s: n+1 grid values; Q1, Q2: (n+1) x m row-major path derivatives; vmax, amax: m;
// xcap: n+1 upper bounds of the squared path speed. Outputs t, x, u: n+1 each
// (u[n] = 0). Returns a ToppStatus.
inline int toppCore(const double* s, size_t n1, size_t m, const double* Q1, const double* Q2, const double* vmax,
                    const double* amax, const double* xcap, double* t, double* x, double* u) {
  const double inf = std::numeric_limits<double>::infinity();
  const size_t n = n1 - 1;
  std::vector<double> d(n), alpha(n1 * m), beta(n1 * m), gamma(n1 * m), xmax(n1);
  for (size_t i = 0; i < n; ++i) d[i] = s[i + 1] - s[i];
  for (size_t i = 0; i < n1; ++i) {
    double zero = inf, speed = inf;
    for (size_t c = 0; c < m; ++c) {
      const double q1 = Q1[i * m + c], q2 = Q2[i * m + c];
      const bool small = std::fabs(q1) < 1e-12;
      // numpy: where(small, -inf, -amax/abs(Q1)); gamma = -alpha; where(small, 0., -Q2/Q1)
      alpha[i * m + c] = small ? -inf : (-amax[c]) / std::fabs(q1);
      gamma[i * m + c] = -alpha[i * m + c];
      beta[i * m + c] = small ? 0. : (-q2) / q1;
      const double z = (small && std::fabs(q2) > 1e-12) ? amax[c] / std::fmax(std::fabs(q2), 1e-300) : inf;
      if (z < zero) zero = z;
      const double v = small ? inf : vmax[c] / std::fabs(q1);
      if (v < speed) speed = v;
    }
    // pair: gap/slope where slope > 0 and gap finite (slope[a,b] = beta_a - beta_b, gap = gamma_b - alpha_a)
    double pair = inf;
    for (size_t a = 0; a < m; ++a)
      for (size_t b = 0; b < m; ++b) {
        const double slope = beta[i * m + a] - beta[i * m + b];
        const double gap = gamma[i * m + b] - alpha[i * m + a];
        if (slope > 0 && std::isfinite(gap)) {
          const double p = gap / slope;
          if (p < pair) pair = p;
        }
      }
    // np.minimum.reduce([speed**2, zero, pair, xcap]) (NaN propagates)
    double value = speed * speed;
    for (const double w : {zero, pair, xcap[i]}) value = (std::isnan(value) || std::isnan(w)) ? std::nan("") : (w < value ? w : value);
    xmax[i] = value;
    if (!std::isfinite(value) || value < 0) return TOPP_UNBOUNDED_SPEED;
  }
  // Backward: largest x from which the end can still be reached at rest.
  std::vector<double> k(n1, 0.);
  for (size_t ii = n; ii-- > 0;) {
    const size_t i = ii;
    double best = xmax[i];
    const double two = 2 * d[i], nxt = k[i + 1];
    for (size_t c = 0; c < m; ++c) {
      const double a_ = alpha[i * m + c], b_ = beta[i * m + c];
      if (a_ == -inf) continue;
      const double coef = 1. + two * b_;
      if (coef > 0) {
        const double val = (nxt - two * a_) / coef;
        if (val < best) best = val;              // builtin min(best, val)
      }
    }
    k[i] = (0. > best) ? 0. : best;              // builtin max(best, 0.)
  }
  // Forward: largest admissible acceleration that stays controllable.
  for (size_t i = 0; i < n1; ++i) { x[i] = 0.; u[i] = 0.; }
  for (size_t i = 0; i < n; ++i) {
    double hi = 0.; bool first = true;
    for (size_t c = 0; c < m; ++c) {
      const double v = gamma[i * m + c] + beta[i * m + c] * x[i];
      if (first || v < hi) { hi = v; first = false; }   // builtin min over the columns
    }
    const double cand = x[i] + 2 * d[i] * hi;
    const double lo = (cand < k[i + 1]) ? cand : k[i + 1];   // builtin min(k[i+1], cand)
    x[i + 1] = (lo > 0.) ? lo : 0.;                          // builtin max(0., lo)
    u[i] = (x[i + 1] - x[i]) / (2 * d[i]);
  }
  x[n] = 0.;
  std::vector<double> root(n1);
  for (size_t i = 0; i < n1; ++i) root[i] = std::sqrt(std::isnan(x[i]) ? x[i] : (x[i] > 0. ? x[i] : (x[i] < 0. ? 0. : x[i])));
  for (size_t i = 0; i < n; ++i)
    if (root[i] + root[i + 1] <= 0) return TOPP_STALLED;
  t[0] = 0.;
  double acc = 0.;
  for (size_t i = 0; i < n; ++i) {
    const double w = 2 * d[i] / (root[i] + root[i + 1]);
    acc = (i == 0) ? w : acc + w;
    t[i + 1] = acc;
  }
  u[n] = 0.;
  return TOPP_OK;
}

}  // namespace m710
