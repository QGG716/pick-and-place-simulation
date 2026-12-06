// lin_time_parametrization PATH_TOPP in C++ (round 2, task 2026-12-05 section 4 step 1, user
// decisions D7/"直接做整条车道" 2026-12-06): a port of workbench/single_carton/lin_retiming.py
// retime() with topp_implementation NATIVE_LIBRARY, for the in-process candidate lane.
//
// Every floating-point expression follows the Python reference operand by operand:
// - TCP poses: tcp_fk.h (bitwise equal to CoordinateModel.tcp);
// - np.linalg.norm / np.dot of 3-vectors: s = 0; s = s + x0*y0; s = s + x1*y1; s = s + x2*y2 (no
//   fused multiply-add; measured on the field PC, docs/evidence/20261205_round2/4_1_step1);
// - trace(a.T @ b) of 3x3 blocks: each diagonal element an ascending FMA chain (OpenBLAS dgemm),
//   then ((d0 + d1) + d2);
// - scipy 1.15 CubicSpline(sigma, q, axis=0, bc 'not-a-knot'): the banded system and boundary rows
//   of _cubic.py, solved by a port of LAPACK dgtsv (NRHS > 2 branch), CubicHermiteSpline
//   coefficients, PPoly evaluation as scipy's _ppoly evaluate_poly1 / find_interval_ascending;
//   n == 3 (scipy solves a dense 3x3 system with dgesv) is not ported: the caller retimes in
//   Python (RETIME_DELEGATED_TO_PYTHON, recorded);
// - np.linspace, np.interp (binary_search_with_guess semantics, precomputed slopes), np.round
//   (half to even), builtin min/max tie rules;
// - the passes: topp.h (bitwise equal to the Python reference).
// Compile with -ffp-contract=off. Bitwise equality with Python is checked on saved Pilz LIN
// results (tests/test_software_gap_round2_20261205.py) before the lane switch may be used.
// Header only, no ROS/MoveIt.
#pragma once
#include <algorithm>
#include <cmath>
#include <cstddef>
#include <limits>
#include <string>
#include <vector>

#include "tcp_fk.h"
#include "topp.h"

namespace m710 {

struct LinRetimeChain {
  const double* base = nullptr;   // 16
  const FkJoint* joints = nullptr;
  size_t joint_count = 0;
  const double* world = nullptr;  // 16
  const double* tool = nullptr;   // 16
};

struct LinRetimeResult {
  // "" on success; a RetimingUnavailable reason (LIN_RETIME_...); "RETIME_DELEGATED_TO_PYTHON"
  // when this case is not ported; "ERROR:..." for an error the Python reference raises as a
  // non-retiming exception (the caller re-raises it).
  std::string error;
  std::vector<double> t, q, v, a;  // knots: t (k), q / v / a (k x 6, row-major)
  size_t grid_points = 0, knots = 0;
  double duration_s = 0., path_length_m = 0., deviation_m = 0.;
};

namespace lin_retime_detail {

inline double dot3(const double* x, const double* y) {
  double s = 0.;
  s = s + x[0] * y[0];
  s = s + x[1] * y[1];
  s = s + x[2] * y[2];
  return s;
}
inline double norm3(const double* x) { return std::sqrt(dot3(x, x)); }

// Python float(np.arccos(np.clip((np.trace(a.T @ b) - 1.) / 2., -1., 1.))), a and b the rotation
// blocks of row-major 4x4 poses.
inline double rotationAngle(const double* A, const double* B) {
  double d[3];
  for (int i = 0; i < 3; ++i) {
    double s = A[0 * 4 + i] * B[0 * 4 + i];
    s = std::fma(A[1 * 4 + i], B[1 * 4 + i], s);
    s = std::fma(A[2 * 4 + i], B[2 * 4 + i], s);
    d[i] = s;
  }
  double tr = d[0];
  tr = tr + d[1];
  tr = tr + d[2];
  double c = (tr - 1.) / 2.;
  // np.clip(c, -1, 1) = minimum(maximum(c, -1), 1) (NaN propagates)
  if (!std::isnan(c)) c = c < -1. ? -1. : (c > 1. ? 1. : c);
  return std::acos(c);
}

// LAPACK dgtsv, NRHS > 2 branch (scipy solve_banded((1,1), ...) with 6 right-hand sides).
// dl: n-1, d: n, du: n-1, b: n x nrhs row-major (b[i * nrhs + j] = B(i+1, j+1)). Returns
// LAPACK's INFO (0 = success, i > 0 = U(i,i) is exactly zero).
inline int gtsv(size_t n, size_t nrhs, std::vector<double>& dl, std::vector<double>& d, std::vector<double>& du,
                std::vector<double>& b) {
  if (n == 0) return 0;
  auto B = [&](size_t i, size_t j) -> double& { return b[i * nrhs + j]; };  // 0-based
  for (size_t i = 0; i + 2 < n; ++i) {
    if (std::fabs(d[i]) >= std::fabs(dl[i])) {
      if (d[i] != 0.) {
        const double fact = dl[i] / d[i];
        d[i + 1] = d[i + 1] - fact * du[i];
        for (size_t j = 0; j < nrhs; ++j) B(i + 1, j) = B(i + 1, j) - fact * B(i, j);
      } else {
        return int(i + 1);
      }
      dl[i] = 0.;
    } else {
      const double fact = d[i] / dl[i];
      d[i] = dl[i];
      double temp = d[i + 1];
      d[i + 1] = du[i] - fact * temp;
      dl[i] = du[i + 1];
      du[i + 1] = -fact * dl[i];
      du[i] = temp;
      for (size_t j = 0; j < nrhs; ++j) {
        temp = B(i, j);
        B(i, j) = B(i + 1, j);
        B(i + 1, j) = temp - fact * B(i + 1, j);
      }
    }
  }
  if (n > 1) {
    const size_t i = n - 2;
    if (std::fabs(d[i]) >= std::fabs(dl[i])) {
      if (d[i] != 0.) {
        const double fact = dl[i] / d[i];
        d[i + 1] = d[i + 1] - fact * du[i];
        for (size_t j = 0; j < nrhs; ++j) B(i + 1, j) = B(i + 1, j) - fact * B(i, j);
      } else {
        return int(i + 1);
      }
    } else {
      const double fact = d[i] / dl[i];
      d[i] = dl[i];
      const double temp = d[i + 1];
      d[i + 1] = du[i] - fact * temp;
      du[i] = temp;
      for (size_t j = 0; j < nrhs; ++j) {
        const double tb = B(i, j);
        B(i, j) = B(i + 1, j);
        B(i + 1, j) = tb - fact * B(i + 1, j);
      }
    }
  }
  if (d[n - 1] == 0.) return int(n);
  for (size_t j = 0; j < nrhs; ++j) {
    B(n - 1, j) = B(n - 1, j) / d[n - 1];
    if (n > 1) B(n - 2, j) = (B(n - 2, j) - du[n - 2] * B(n - 1, j)) / d[n - 2];
    for (size_t ii = n - 2; ii-- > 0;) {
      const size_t i = ii;
      B(i, j) = (B(i, j) - du[i] * B(i + 1, j) - dl[i] * B(i + 2, j)) / d[i];
    }
  }
  return 0;
}

// scipy PPoly built by CubicSpline (k = 4 coefficient rows, m = 6 columns).
struct CubicPPoly {
  std::vector<double> x;                    // breakpoints (n)
  std::vector<double> c0, c1, c2, c3;       // (n-1) x m each, c0 = highest order
  size_t m = 6;

  // find_interval_ascending (extrapolate True): x[i] <= xval < x[i+1], xval == x[-1] -> n-2.
  size_t interval(double xval) const {
    const size_t nx = x.size();
    if (!(x[0] <= xval && xval <= x[nx - 1])) return xval < x[0] ? 0 : nx - 2;
    if (xval == x[nx - 1]) return nx - 2;
    size_t j = size_t(std::upper_bound(x.begin(), x.end(), xval) - x.begin());
    return j == 0 ? 0 : j - 1;
  }
  // evaluate_poly1(s, c, ci, cj, dx), dx in 0..2
  double eval1(double s, size_t ci, size_t cj, int dx) const {
    const double* rows[4] = {&c0[ci * m + cj], &c1[ci * m + cj], &c2[ci * m + cj], &c3[ci * m + cj]};
    double res = 0.0, z = 1.0;
    for (int kp = 0; kp < 4; ++kp) {
      double prefactor;
      if (dx == 0) prefactor = 1.0;
      else {
        if (kp < dx) continue;
        prefactor = 1.0;
        for (int k = kp; k > kp - dx; --k) prefactor *= k;
      }
      res = res + *rows[4 - kp - 1] * z * prefactor;
      if (kp < 3 && kp >= dx) z *= s;
    }
    return res;
  }
  // out: len(xs) x m
  void evaluate(const std::vector<double>& xs, int dx, std::vector<double>& out) const {
    out.assign(xs.size() * m, 0.);
    for (size_t ip = 0; ip < xs.size(); ++ip) {
      const size_t i = interval(xs[ip]);
      for (size_t jp = 0; jp < m; ++jp) out[ip * m + jp] = eval1(xs[ip] - x[i], i, jp, dx);
    }
  }
};

// CubicSpline(x, y, axis=0) with 'not-a-knot' on both ends, y: n x m. Returns "" or
// "RETIME_DELEGATED_TO_PYTHON" (n == 3) or "ERROR:..." for a scipy exception.
inline std::string cubicSpline(const std::vector<double>& x, const std::vector<double>& y, size_t m, CubicPPoly& out) {
  const size_t n = x.size();
  if (n < 2) return "ERROR:`x` must contain at least 2 elements.";
  std::vector<double> dx(n - 1);
  for (size_t i = 0; i + 1 < n; ++i) dx[i] = x[i + 1] - x[i];
  for (double v : dx)
    if (!(v > 0.)) return "ERROR:`x` must be strictly increasing sequence.";
  if (n == 3) return "RETIME_DELEGATED_TO_PYTHON";
  std::vector<double> slope((n - 1) * m);
  for (size_t i = 0; i + 1 < n; ++i)
    for (size_t j = 0; j < m; ++j) slope[i * m + j] = (y[(i + 1) * m + j] - y[i * m + j]) / dx[i];
  // A = zeros((3, n)): A[0] upper (du = A[0, 1:]), A[1] diagonal, A[2] lower (dl = A[2, :-1]).
  std::vector<double> A0(n, 0.), A1(n, 0.), A2(n, 0.), b(n * m, 0.);
  for (size_t i = 1; i + 1 < n; ++i) A1[i] = 2 * (dx[i - 1] + dx[i]);
  for (size_t i = 2; i < n; ++i) A0[i] = dx[i - 2];
  for (size_t i = 0; i + 2 < n; ++i) A2[i] = dx[i + 1];
  for (size_t i = 1; i + 1 < n; ++i)
    for (size_t j = 0; j < m; ++j) b[i * m + j] = 3 * (dx[i] * slope[(i - 1) * m + j] + dx[i - 1] * slope[i * m + j]);
  if (n == 2) {
    // not-a-knot at both ends with two points: bc = (1, slope[0]) on both ends.
    A1[0] = 1; A0[1] = 0;
    for (size_t j = 0; j < m; ++j) b[0 * m + j] = slope[j];
    A1[n - 1] = 1; A2[n - 2] = 0;
    for (size_t j = 0; j < m; ++j) b[(n - 1) * m + j] = slope[j];
  } else {
    A1[0] = dx[1];
    A0[1] = x[2] - x[0];
    const double d = x[2] - x[0];
    for (size_t j = 0; j < m; ++j)
      b[0 * m + j] = ((dx[0] + 2 * d) * dx[1] * slope[0 * m + j] + (dx[0] * dx[0]) * slope[1 * m + j]) / d;
    A1[n - 1] = dx[n - 3];
    A2[n - 2] = x[n - 1] - x[n - 3];
    const double e = x[n - 1] - x[n - 3];
    for (size_t j = 0; j < m; ++j)
      b[(n - 1) * m + j] = ((dx[n - 2] * dx[n - 2]) * slope[(n - 3) * m + j] + (2 * e + dx[n - 2]) * dx[n - 3] * slope[(n - 2) * m + j]) / e;
  }
  std::vector<double> du(A0.begin() + 1, A0.end()), dl(A2.begin(), A2.end() - 1), dd(A1);
  const int info = gtsv(n, m, dl, dd, du, b);
  if (info > 0) return "ERROR:singular matrix";
  // CubicHermiteSpline(x, y, s): slope recomputed identically.
  out.x = x; out.m = m;
  out.c0.assign((n - 1) * m, 0.); out.c1 = out.c0; out.c2 = out.c0; out.c3 = out.c0;
  for (size_t i = 0; i + 1 < n; ++i)
    for (size_t j = 0; j < m; ++j) {
      const double sl = slope[i * m + j];
      const double t = (b[i * m + j] + b[(i + 1) * m + j] - 2 * sl) / dx[i];
      out.c0[i * m + j] = t / dx[i];
      out.c1[i * m + j] = (sl - b[i * m + j]) / dx[i] - t;
      out.c2[i * m + j] = b[i * m + j];
      out.c3[i * m + j] = y[i * m + j];
    }
  return "";
}

// np.linspace(start, stop, num) with endpoint=True (start, stop finite, num >= 2).
inline std::vector<double> linspace(double start, double stop, size_t num) {
  std::vector<double> y(num);
  const double delta = stop - start;
  const double div = double(num - 1);
  const double step = delta / div;
  if (step == 0) {
    for (size_t i = 0; i < num; ++i) y[i] = (double(i) / div) * delta;
  } else {
    for (size_t i = 0; i < num; ++i) y[i] = double(i) * step;
  }
  for (size_t i = 0; i < num; ++i) y[i] += start;
  if (num > 1) y[num - 1] = stop;
  return y;
}

// np.interp(z, xp, fp) (left = fp[0], right = fp[-1]).
inline std::vector<double> interp(const std::vector<double>& z, const std::vector<double>& xp, const std::vector<double>& fp) {
  const size_t lenxp = xp.size(), lenx = z.size();
  std::vector<double> res(lenx);
  const double lval = fp[0], rval = fp[lenxp - 1];
  if (lenxp == 1) {
    for (size_t i = 0; i < lenx; ++i) res[i] = z[i] < xp[0] ? lval : (z[i] > xp[0] ? rval : fp[0]);
    return res;
  }
  std::vector<double> slopes;
  const bool pre = lenxp <= lenx;
  if (pre) {
    slopes.resize(lenxp - 1);
    for (size_t i = 0; i + 1 < lenxp; ++i) slopes[i] = (fp[i + 1] - fp[i]) / (xp[i + 1] - xp[i]);
  }
  for (size_t i = 0; i < lenx; ++i) {
    const double xv = z[i];
    if (std::isnan(xv)) { res[i] = xv; continue; }
    long j;
    if (xv > xp[lenxp - 1]) j = long(lenxp);
    else if (xv < xp[0]) j = -1;
    else j = long(std::upper_bound(xp.begin(), xp.end(), xv) - xp.begin()) - 1;
    if (j == -1) res[i] = lval;
    else if (j == long(lenxp)) res[i] = rval;
    else if (j == long(lenxp) - 1) res[i] = fp[size_t(j)];
    else if (xp[size_t(j)] == xv) res[i] = fp[size_t(j)];
    else {
      const size_t k = size_t(j);
      const double slope = pre ? slopes[k] : (fp[k + 1] - fp[k]) / (xp[k + 1] - xp[k]);
      double r = slope * (xv - xp[k]) + fp[k];
      if (std::isnan(r)) {
        r = slope * (xv - xp[k + 1]) + fp[k + 1];
        if (std::isnan(r) && fp[k] == fp[k + 1]) r = fp[k];
      }
      res[i] = r;
    }
  }
  return res;
}

// _deviation_of(p, start, end)
inline double deviationOf(const double* p, const double* start, const double* end) {
  double axis[3] = {end[0] - start[0], end[1] - start[1], end[2] - start[2]};
  const double length = norm3(axis);
  double r[3] = {p[0] - start[0], p[1] - start[1], p[2] - start[2]};
  if (length < 1e-12) return norm3(r);
  for (double& v : axis) v = v / length;
  const double along = dot3(r, axis);
  double w[3];
  for (int k = 0; k < 3; ++k) w[k] = r[k] - along * axis[k];
  return norm3(w);
}

}  // namespace lin_retime_detail

// lin_retiming.retime(waypoints, tcp, velocity, acceleration, cartesian, fraction,
// grid_points=None or the given value, implementation='NATIVE_LIBRARY').
inline LinRetimeResult linRetime(const double* waypoints, size_t count, const LinRetimeChain& chain, const double* velocity,
                                 const double* acceleration, double vc, double ac, double wc, double fraction,
                                 size_t grid_points = 0) {
  using namespace lin_retime_detail;
  LinRetimeResult out;
  const double inf = std::numeric_limits<double>::infinity();
  bool finite = count >= 2;
  for (size_t i = 0; finite && i < count * 6; ++i) finite = std::isfinite(waypoints[i]);
  if (!finite) { out.error = "LIN_RETIME_INVALID_WAYPOINTS"; return out; }
  std::vector<double> poses(count * 16);
  if (!tcpPoses(chain.base, chain.joints, chain.joint_count, chain.world, chain.tool, waypoints, count, poses.data())) {
    out.error = "ERROR:TCP_CHAIN_WITHOUT_LINK_6"; return out;
  }
  std::vector<double> step(count - 1), turn(count - 1);
  for (size_t k = 0; k + 1 < count; ++k) {
    const double* A = &poses[k * 16];
    const double* B = &poses[(k + 1) * 16];
    double dpos[3] = {B[3] - A[3], B[7] - A[7], B[11] - A[11]};
    step[k] = norm3(dpos);
    turn[k] = rotationAngle(A, B);
  }
  std::vector<size_t> keep_index{0};
  std::vector<double> sigma{0.}, turns;
  double acc = 0.;
  bool first = true;
  for (size_t k = 0; k + 1 < count; ++k)
    if (step[k] > 1e-9) {
      keep_index.push_back(k + 1);
      acc = first ? step[k] : acc + step[k];
      first = false;
      sigma.push_back(acc);
      turns.push_back(turn[k]);
    }
  if (keep_index.size() < 2) { out.error = "LIN_RETIME_NO_TRANSLATION"; return out; }
  const size_t nq = keep_index.size();
  std::vector<double> q(nq * 6);
  for (size_t i = 0; i < nq; ++i)
    for (size_t j = 0; j < 6; ++j) q[i * 6 + j] = waypoints[keep_index[i] * 6 + j];
  const double length = sigma.back();
  if (length < 1e-4) { out.error = "LIN_RETIME_PATH_TOO_SHORT"; return out; }
  CubicPPoly spline;
  const std::string sp = cubicSpline(sigma, q, 6, spline);
  if (!sp.empty()) { out.error = sp; return out; }
  size_t n = grid_points;
  if (n == 0) n = std::min<size_t>(4000, std::max<size_t>(400, 40 * nq));
  const std::vector<double> s = linspace(0., length, n + 1);
  std::vector<double> q1, q2;
  spline.evaluate(s, 1, q1);
  spline.evaluate(s, 2, q2);
  std::vector<double> rate(n + 1, 0.);
  if (!turns.empty()) {
    std::vector<double> mid(sigma.size() - 1), fp(sigma.size() - 1);
    for (size_t i = 0; i + 1 < sigma.size(); ++i) {
      mid[i] = (sigma[i] + sigma[i + 1]) / 2;
      fp[i] = turns[i] / (sigma[i + 1] - sigma[i]);
    }
    rate = interp(s, mid, fp);
  }
  double vmax[7], amax[7];
  for (int j = 0; j < 6; ++j) { vmax[j] = velocity[j] * fraction; amax[j] = acceleration[j] * fraction; }
  if (!(vc > 0 && ac > 0 && wc > 0)) { out.error = "LIN_RETIME_INVALID_CARTESIAN_LIMITS"; return out; }
  vmax[6] = vc; amax[6] = ac;
  std::vector<double> xcap(n + 1), Q1((n + 1) * 7), Q2((n + 1) * 7);
  for (size_t i = 0; i <= n; ++i) {
    if (rate[i] > 1e-12) {
      const double w = wc / (rate[i] > 1e-12 ? rate[i] : 1e-12);
      xcap[i] = w * w;
    } else {
      xcap[i] = inf;
    }
    for (size_t j = 0; j < 6; ++j) { Q1[i * 7 + j] = q1[i * 6 + j]; Q2[i * 7 + j] = q2[i * 6 + j]; }
    Q1[i * 7 + 6] = 1.; Q2[i * 7 + 6] = 0.;
  }
  std::vector<double> t(n + 1), x(n + 1), u(n + 1);
  const int status = toppCore(s.data(), n + 1, 7, Q1.data(), Q2.data(), vmax, amax, xcap.data(), t.data(), x.data(), u.data());
  if (status == TOPP_UNBOUNDED_SPEED) { out.error = "LIN_RETIME_UNBOUNDED_SPEED"; return out; }
  if (status == TOPP_STALLED) { out.error = "LIN_RETIME_STALLED"; return out; }
  // _knots
  std::vector<double> root(n + 1);
  for (size_t i = 0; i <= n; ++i) {
    const double xi = std::isnan(x[i]) ? x[i] : (x[i] > 0. ? x[i] : (x[i] < 0. ? 0. : x[i]));
    root[i] = std::sqrt(xi);
  }
  std::vector<double> positions;
  spline.evaluate(s, 0, positions);
  const double T = t[n];
  const double per = T / 300.;
  const double floor_dt = per >= 1e-3 ? per : 1e-3;        // builtin max(T/300., 1e-3)
  const double ratio = std::ceil(T / floor_dt);
  long long by_time = (long long)ratio;                     // int(np.ceil(...))
  long long want = std::max<long long>(std::max<long long>((long long)nq, 50), by_time);
  const size_t knot_count = size_t(std::min<long long>((long long)(n + 1), want));
  std::vector<long> index;
  {
    const std::vector<double> lin = linspace(0., double(n), knot_count);
    for (double v : lin) index.push_back(long(std::nearbyint(v)));
    index.push_back(0); index.push_back(long(n));
    std::sort(index.begin(), index.end());
    index.erase(std::unique(index.begin(), index.end()), index.end());
  }
  out.t.reserve(index.size());
  std::vector<double> chosen;
  chosen.reserve(index.size() * 6);
  for (long ii : index) {
    const size_t i = size_t(ii);
    out.t.push_back(t[i]);
    for (size_t j = 0; j < 6; ++j) {
      double v = q1[i * 6 + j] * root[i];
      double a = q2[i * 6 + j] * x[i] + q1[i * 6 + j] * u[i];
      if (i == 0 || i == n) { v = 0.; a = 0.; }
      out.q.push_back(positions[i * 6 + j]);
      out.v.push_back(v);
      out.a.push_back(a);
      chosen.push_back(positions[i * 6 + j]);
    }
  }
  std::vector<double> at(index.size() * 16);
  tcpPoses(chain.base, chain.joints, chain.joint_count, chain.world, chain.tool, chosen.data(), index.size(), at.data());
  const double start[3] = {poses[3], poses[7], poses[11]};
  const double* L = &poses[(count - 1) * 16];
  const double end[3] = {L[3], L[7], L[11]};
  double deviation = 0.;
  for (size_t k = 0; k < index.size(); ++k) {
    const double p[3] = {at[k * 16 + 3], at[k * 16 + 7], at[k * 16 + 11]};
    const double dv = deviationOf(p, start, end);
    if (k == 0 || dv > deviation) deviation = dv;          // builtin max: first maximal
  }
  out.grid_points = n + 1;
  out.knots = index.size();
  out.duration_s = T;
  out.path_length_m = length;
  out.deviation_m = deviation;
  return out;
}

}  // namespace m710
