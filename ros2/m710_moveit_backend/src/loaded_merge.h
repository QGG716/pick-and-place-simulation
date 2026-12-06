// cycle_structure.loaded_motion DETACH_TRANSFER_ONE_SEGMENT geometry and timing in C++ (round 2, task
// 2026-12-05 section 4 step 1, slice DETACH_TRANSFER of the in-process candidate lane; user decision
// 2026-12-06 "直接做整条车道"): a port of workbench/single_carton/loaded_merge.py (blended_path,
// path_grid, _timed, interpolation_peaks, retime, straight_path, line_path, joined_at_rest) with
// topp_implementation NATIVE_LIBRARY.
//
// Arithmetic follows the Python reference operand by operand (compile with -ffp-contract=off
// -fno-builtin-sin -fno-builtin-cos -fno-builtin-pow), with numpy's rules as measured on the field PC
// (docs/evidence/20261205_round2/4_1_step1):
// - sum / add.reduce: pairwise summation from 0 (8 accumulators above 8 elements, blocks of 128);
//   np.linalg.norm(x, axis=1) = sqrt of that sum of elementwise squares; 1-D norm / dot (BLAS ddot,
//   n <= 6): s = 0 + x0*y0 + x1*y1 + ... without fused multiply-add;
// - (m x 3) @ (3,) (BLAS dgemv, m >= 2): fma(a2, x2, fma(a0, x0, a1*x1));
// - 3x3 / 4x4 matmul (BLAS dgemm, also stacked): ascending FMA chains (tcp_fk.h);
// - array ** 2 = x*x; array ** 3, numpy scalar ** int, Cython double ** int: libm pow;
// - np.interp: binary_search_with_guess (ported with its guess), precomputed slopes;
// - scipy BPoly.from_derivatives / evaluate_bernstein (cephes poch, binom of small integers);
// - the batched FK of plan_detach_transfer's tcp_many: posture._batch_transforms (Rodrigues
//   R = I + s K + (1 - c) K@K, T = (T @ origin) @ R), then (W @ link_6) @ tool.
// Bitwise equality with Python is checked on saved detach paths (tools/check_loaded_merge_native.py)
// and by the planner's start-up self-test before the slice may be used. Header only, no ROS/MoveIt.
#pragma once
#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <string>
#include <vector>

#include "lin_retime.h"
#include "tcp_fk.h"
#include "topp.h"

namespace m710 {
namespace lm {

using Vec6 = std::array<double, 6>;
using Rows = std::vector<Vec6>;

constexpr double MAX_BACK_FRACTION = 1. / 3;  // Python 1/3
constexpr double KNOT_DT_S = .05;
constexpr double FK_STEP_RAD = 1e-4;

struct Unavailable {
  std::string reason;
};

// ---- numpy primitives ------------------------------------------------------------------------
inline double pwSum(const double* a, long n, long stride = 1) {
  if (n < 8) {
    double r = 0.;
    for (long i = 0; i < n; ++i) r += a[i * stride];
    return r;
  }
  if (n <= 128) {
    double r[8];
    for (int j = 0; j < 8; ++j) r[j] = a[j * stride];
    long i;
    for (i = 8; i < n - (n % 8); i += 8)
      for (int j = 0; j < 8; ++j) r[j] += a[(i + j) * stride];
    double res = ((r[0] + r[1]) + (r[2] + r[3])) + ((r[4] + r[5]) + (r[6] + r[7]));
    for (; i < n; ++i) res += a[i * stride];
    return res;
  }
  long n2 = n / 2;
  n2 -= n2 % 8;
  return pwSum(a, n2, stride) + pwSum(a + n2 * stride, n - n2, stride);
}
// np.linalg.norm(rows, axis=1) for one row of m values
inline double rowNorm(const double* x, int m) {
  double sq[8];
  for (int i = 0; i < m; ++i) sq[i] = x[i] * x[i];
  return std::sqrt(pwSum(sq, m));
}
// np.linalg.norm / np.dot of 1-D vectors (BLAS ddot, small n)
inline double dotPlain(const double* x, const double* y, int m) {
  double s = 0.;
  for (int i = 0; i < m; ++i) s = s + x[i] * y[i];
  return s;
}
inline double norm1(const double* x, int m) { return std::sqrt(dotPlain(x, x, m)); }
// (m x 3) @ (3,) row value (BLAS dgemv, m >= 2)
inline double gemv3(const double* a, const double* x) { return std::fma(a[2], x[2], std::fma(a[0], x[0], a[1] * x[1])); }
// builtin max(a, b) / min(a, b)
inline double pyMax(double a, double b) { return b > a ? b : a; }
inline double pyMin(double a, double b) { return b < a ? b : a; }
inline double degrees(double x) { return x * (180.0 / 3.141592653589793); }

// numpy binary_search_with_guess
inline long searchGuess(double key, const double* arr, long len, long guess) {
  const long LIKELY_IN_CACHE_SIZE = 8;
  long imin = 0, imax = len;
  if (key > arr[len - 1]) return len;
  if (key < arr[0]) return -1;
  if (len <= 4) {
    long i;
    for (i = 1; i < len && key >= arr[i]; ++i) {}
    return i - 1;
  }
  if (guess > len - 3) guess = len - 3;
  if (guess < 1) guess = 1;
  if (key < arr[guess]) {
    if (key < arr[guess - 1]) {
      imax = guess - 1;
      if (guess > LIKELY_IN_CACHE_SIZE && key >= arr[guess - LIKELY_IN_CACHE_SIZE]) imin = guess - LIKELY_IN_CACHE_SIZE;
    } else {
      return guess - 1;
    }
  } else {
    if (key < arr[guess + 1]) return guess;
    if (key < arr[guess + 2]) return guess + 1;
    imin = guess + 2;
    if (guess < len - LIKELY_IN_CACHE_SIZE - 1 && key < arr[guess + LIKELY_IN_CACHE_SIZE]) imax = guess + LIKELY_IN_CACHE_SIZE;
  }
  while (imin < imax) {
    const long imid = imin + ((imax - imin) >> 1);
    if (key >= arr[imid]) imin = imid + 1;
    else imax = imid;
  }
  return imin - 1;
}
// np.interp(z, xp, fp)
inline std::vector<double> interp(const std::vector<double>& z, const std::vector<double>& xp, const std::vector<double>& fp) {
  const long lenxp = long(xp.size()), lenx = long(z.size());
  std::vector<double> res(z.size());
  const double lval = fp[0], rval = fp[lenxp - 1];
  if (lenxp == 1) {
    for (long i = 0; i < lenx; ++i) res[i] = z[i] < xp[0] ? lval : (z[i] > xp[0] ? rval : fp[0]);
    return res;
  }
  std::vector<double> slopes;
  const bool pre = lenxp <= lenx;
  if (pre) {
    slopes.resize(lenxp - 1);
    for (long i = 0; i < lenxp - 1; ++i) slopes[i] = (fp[i + 1] - fp[i]) / (xp[i + 1] - xp[i]);
  }
  long j = 0;
  for (long i = 0; i < lenx; ++i) {
    const double xv = z[i];
    if (std::isnan(xv)) { res[i] = xv; continue; }
    j = searchGuess(xv, xp.data(), lenxp, j);
    if (j == -1) res[i] = lval;
    else if (j == lenxp) res[i] = rval;
    else if (j == lenxp - 1) res[i] = fp[j];
    else if (xp[j] == xv) res[i] = fp[j];
    else {
      const double slope = pre ? slopes[j] : (fp[j + 1] - fp[j]) / (xp[j + 1] - xp[j]);
      double r = slope * (xv - xp[j]) + fp[j];
      if (std::isnan(r)) {
        r = slope * (xv - xp[j + 1]) + fp[j + 1];
        if (std::isnan(r) && fp[j] == fp[j + 1]) r = fp[j];
      }
      res[i] = r;
    }
  }
  return res;
}
inline std::vector<double> uniqueSorted(std::vector<double> v) {
  std::sort(v.begin(), v.end());
  v.erase(std::unique(v.begin(), v.end()), v.end());
  return v;
}
inline Rows evalRows(const lin_retime_detail::CubicPPoly& sp, const std::vector<double>& xs, int dx) {
  std::vector<double> flat;
  sp.evaluate(xs, dx, flat);
  Rows out(xs.size());
  for (size_t i = 0; i < xs.size(); ++i)
    for (int j = 0; j < 6; ++j) out[i][j] = flat[i * 6 + j];
  return out;
}
inline Vec6 evalOne(const lin_retime_detail::CubicPPoly& sp, double x, int dx) { return evalRows(sp, {x}, dx)[0]; }

// ---- kinematics -----------------------------------------------------------------------------
// CoordinateModel.tcp positions / poses (tcp_fk.h)
struct Model {
  LinRetimeChain tcp;                // CoordinateModel.tcp chain
  // posture._batch_transforms chain (plan_detach_transfer's tcp_many): base, 6 x (origin, axis); the
  // link_6 frame is after the sixth joint; world_from_base and tool as for tcp.
  std::vector<double> posture_base;  // 16
  std::vector<double> posture_origins, posture_axes;  // 6 x 16, 6 x 3 (the policy's axes, unnormalised)
  bool has_posture = false;
};
inline std::vector<double> tcpPoses(const Model& m, const Rows& Q) {
  std::vector<double> flat(Q.size() * 6), out(Q.size() * 16);
  for (size_t i = 0; i < Q.size(); ++i)
    for (int j = 0; j < 6; ++j) flat[i * 6 + j] = Q[i][j];
  m710::tcpPoses(m.tcp.base, m.tcp.joints, m.tcp.joint_count, m.tcp.world, m.tcp.tool, flat.data(), Q.size(), out.data());
  return out;
}
// posture._batch_transforms + W @ frames @ tool
inline std::vector<double> postureTcp(const Model& m, const Rows& Q) {
  std::vector<double> out(Q.size() * 16);
  for (size_t n = 0; n < Q.size(); ++n) {
    double T[16], next[16], R[16];
    for (int k = 0; k < 16; ++k) T[k] = m.posture_base[k];
    for (int i = 0; i < 6; ++i) {
      double k[3] = {m.posture_axes[3 * i], m.posture_axes[3 * i + 1], m.posture_axes[3 * i + 2]};
      const double nk = norm1(k, 3);
      for (double& v : k) v = v / nk;
      const double K[9] = {0, -k[2], k[1], k[2], 0, -k[0], -k[1], k[0], 0};
      double KK[9];
      for (int r = 0; r < 3; ++r)
        for (int c = 0; c < 3; ++c) {
          double s = K[3 * r] * K[c];
          s = std::fma(K[3 * r + 1], K[3 + c], s);
          s = std::fma(K[3 * r + 2], K[6 + c], s);
          KK[3 * r + c] = s;
        }
      const double sn = std::sin(Q[n][i]), cs = std::cos(Q[n][i]);
      for (int z = 0; z < 16; ++z) R[z] = 0.;
      for (int r = 0; r < 3; ++r)
        for (int c = 0; c < 3; ++c) {
          const double eye = r == c ? 1. : 0.;
          R[4 * r + c] = (eye + sn * K[3 * r + c]) + (1 - cs) * KK[3 * r + c];
        }
      R[15] = 1.;
      fkMatmul4(T, &m.posture_origins[16 * i], next);
      fkMatmul4(next, R, T);
    }
    double wl[16];
    fkMatmul4(m.tcp.world, T, wl);
    fkMatmul4(wl, m.tcp.tool, &out[16 * n]);
  }
  return out;
}

// ---- straight_line / blended_path ---------------------------------------------------------------
struct StraightLine {
  lin_retime_detail::CubicPPoly spline;
  std::vector<double> lam;
  double start[3], axis[3], length;
};
inline StraightLine straightLine(const Model& m, const Rows& W) {
  if (W.size() < 2) throw Unavailable{"MERGE_INVALID_DETACH_WAYPOINTS"};
  for (const auto& r : W)
    for (double v : r)
      if (!std::isfinite(v)) throw Unavailable{"MERGE_INVALID_DETACH_WAYPOINTS"};
  const auto poses = tcpPoses(m, W);
  auto P = [&](size_t i, int k) { return poses[16 * i + 4 * k + 3]; };
  std::vector<size_t> keep{0};
  for (size_t i = 0; i + 1 < W.size(); ++i) {
    const double d[3] = {P(i + 1, 0) - P(i, 0), P(i + 1, 1) - P(i, 1), P(i + 1, 2) - P(i, 2)};
    if (rowNorm(d, 3) > 1e-9) keep.push_back(i + 1);
  }
  if (keep.size() < 2) throw Unavailable{"MERGE_DETACH_HAS_NO_TRANSLATION"};
  StraightLine s;
  s.lam = {0.};
  double acc = 0.;
  for (size_t i = 0; i + 1 < keep.size(); ++i) {
    const size_t a = keep[i], b = keep[i + 1];
    const double d[3] = {P(b, 0) - P(a, 0), P(b, 1) - P(a, 1), P(b, 2) - P(a, 2)};
    const double step = rowNorm(d, 3);
    acc = i == 0 ? step : acc + step;
    s.lam.push_back(acc);
  }
  s.length = s.lam.back();
  const size_t f = keep.front(), l = keep.back();
  const double d[3] = {P(l, 0) - P(f, 0), P(l, 1) - P(f, 1), P(l, 2) - P(f, 2)};
  const double nd = pyMax(norm1(d, 3), 1e-12);
  for (int k = 0; k < 3; ++k) { s.start[k] = P(f, k); s.axis[k] = d[k] / nd; }
  std::vector<double> q;
  for (size_t i : keep)
    for (int j = 0; j < 6; ++j) q.push_back(W[i][j]);
  const std::string e = lin_retime_detail::cubicSpline(s.lam, q, 6, s.spline);
  if (!e.empty()) throw Unavailable{e};
  return s;
}
inline Rows lineSamples(const Vec6& a, const Vec6& b, double step) {
  double big = 0.;
  bool first = true;
  for (int j = 0; j < 6; ++j) {
    const double v = std::fabs(b[j] - a[j]);
    if (first || v > big || std::isnan(v)) big = v;
    first = false;
  }
  const long n = std::max<long>(1, long(std::ceil(big / step)));
  Rows out;
  for (long k = 0; k <= n; ++k) {
    Vec6 r;
    for (int j = 0; j < 6; ++j) r[j] = a[j] + (b[j] - a[j]) * double(k) / double(n);
    out.push_back(r);
  }
  return out;
}
struct Path {
  Rows samples;
  long split = 0, turn_end = 0;
  double back_m = 0, straight_m = 0, pull_m = 0, joint_turn_rad = 0, corner_offset_deg = 0, turn_angle_deg = 0;
  double line_start[3] = {0, 0, 0}, line_axis[3] = {1, 0, 0};
};
// the straight part's samples up to ``at`` (blended_path) or the whole line (straight_path)
inline Rows straightSamples(const StraightLine& s, double at, double step, bool whole) {
  const std::vector<double> fine = lin_retime_detail::linspace(0., at, 4 * s.lam.size() + 1);
  const Rows sf = evalRows(s.spline, fine, 0);
  std::vector<double> joint{0.};
  double acc = 0.;
  for (size_t i = 0; i + 1 < sf.size(); ++i) {
    double d[6];
    for (int j = 0; j < 6; ++j) d[j] = sf[i + 1][j] - sf[i][j];
    const double v = rowNorm(d, 6);
    acc = i == 0 ? v : acc + v;
    joint.push_back(acc);
  }
  const long count = std::max<long>(2, long(std::ceil(joint.back() / step)));
  std::vector<double> grid = interp(lin_retime_detail::linspace(0., joint.back(), size_t(count + 1)), joint, fine);
  for (double v : s.lam)
    if (whole || v < at - 1e-6) grid.push_back(v);
  grid = uniqueSorted(grid);
  std::vector<double> g2{grid[0]};
  for (size_t i = 1; i < grid.size(); ++i)
    if (grid[i] - grid[i - 1] > 1e-6) g2.push_back(grid[i]);
  std::vector<double> g3;
  for (double v : g2)
    if (v < at - 1e-6) g3.push_back(v);
  g3.push_back(at);
  return evalRows(s.spline, g3, 0);
}
inline Path blendedPath(const Model& m, const Rows& W, const Vec6& qR, double back_m, double straight_min_m, double step) {
  const StraightLine s = straightLine(m, W);
  const Vec6 qe = W.back();
  const double back = back_m, at = s.length - back;
  if (back <= 0 || back > MAX_BACK_FRACTION * s.length) throw Unavailable{"MERGE_TURN_LONGER_THAN_A_THIRD_OF_THE_PULL"};
  if (at < straight_min_m - 1e-9) throw Unavailable{"MERGE_TURN_WOULD_START_BEFORE_THE_CARTON_IS_PULLED_OUT"};
  const Rows straight = straightSamples(s, at, step, false);
  const Vec6 p1 = straight.back();
  const Rows tail = evalRows(s.spline, lin_retime_detail::linspace(at, s.length, 64), 0);
  std::vector<double> norms;
  for (size_t i = 0; i + 1 < tail.size(); ++i) {
    double d[6];
    for (int j = 0; j < 6; ++j) d[j] = tail[i + 1][j] - tail[i][j];
    norms.push_back(rowNorm(d, 6));
  }
  const double d1 = pwSum(norms.data(), long(norms.size()));
  double qrqe[6];
  for (int j = 0; j < 6; ++j) qrqe[j] = qR[j] - qe[j];
  const double total = norm1(qrqe, 6);
  if (total < 1e-9 || d1 > total / 2) throw Unavailable{"MERGE_TURN_LONGER_THAN_HALF_THE_TRANSFER_LINE"};
  Vec6 t1 = evalOne(s.spline, at, 1);
  const double nt1 = pyMax(norm1(t1.data(), 6), 1e-12);
  for (double& v : t1) v = v / nt1;
  Vec6 t2, p2;
  for (int j = 0; j < 6; ++j) { t2[j] = qrqe[j] / total; p2[j] = qe[j] + t2[j] * d1; }
  double qp[6];
  for (int j = 0; j < 6; ++j) qp[j] = qe[j] - p1[j];
  const double chord = norm1(qp, 6);
  const double two3 = 2. / 3;
  std::array<Vec6, 4> B;
  for (int j = 0; j < 6; ++j) {
    B[0][j] = p1[j];
    B[1][j] = p1[j] + (t1[j] * two3) * chord;
    B[2][j] = p2[j] - (t2[j] * two3) * d1;
    B[3][j] = p2[j];
  }
  double polygon = 0.;
  for (int k = 0; k < 3; ++k) {
    double d[6];
    for (int j = 0; j < 6; ++j) d[j] = B[k + 1][j] - B[k][j];
    polygon = polygon + norm1(d, 6);
  }
  const long n = std::max<long>(8, long(std::ceil(polygon / step)));
  const std::vector<double> xs = lin_retime_detail::linspace(0., 1., size_t(n + 1));
  Rows turn;
  for (size_t i = 1; i < xs.size(); ++i) {
    const double x = xs[i], u = 1 - x;
    const double u3 = std::pow(u, 3.0), u2 = u * u, x2 = x * x, x3 = std::pow(x, 3.0);
    Vec6 r;
    for (int j = 0; j < 6; ++j) {
      const double a = u3 * B[0][j];
      const double b = ((3 * u2) * x) * B[1][j];
      const double c = ((3 * u) * x2) * B[2][j];
      const double d = x3 * B[3][j];
      r[j] = ((a + b) + c) + d;
    }
    turn.push_back(r);
  }
  Rows line = lineSamples(p2, qR, step);
  Path out;
  out.samples = straight;
  out.samples.insert(out.samples.end(), turn.begin(), turn.end());
  out.samples.insert(out.samples.end(), line.begin() + 1, line.end());
  out.split = long(straight.size()) - 1;
  out.turn_end = out.split + long(turn.size());
  out.back_m = back; out.straight_m = at; out.pull_m = s.length; out.joint_turn_rad = d1;
  for (int k = 0; k < 3; ++k) { out.line_start[k] = s.start[k]; out.line_axis[k] = s.axis[k]; }
  double corner[6];
  for (int j = 0; j < 6; ++j) corner[j] = (((0.125 * B[0][j]) + (0.375 * B[1][j])) + (0.375 * B[2][j])) + (0.125 * B[3][j]) - qe[j];
  out.corner_offset_deg = degrees(norm1(corner, 6));
  double c = dotPlain(t1.data(), t2.data(), 6);
  if (!std::isnan(c)) c = c < -1. ? -1. : (c > 1. ? 1. : c);
  out.turn_angle_deg = degrees(std::acos(c));
  return out;
}
inline Path straightPath(const Model& m, const Rows& W, double step) {
  const StraightLine s = straightLine(m, W);
  Path out;
  out.samples = straightSamples(s, s.length, step, true);
  out.split = long(out.samples.size()) - 1;
  for (int k = 0; k < 3; ++k) { out.line_start[k] = s.start[k]; out.line_axis[k] = s.axis[k]; }
  out.pull_m = s.length;
  return out;
}
inline Path linePath(const Vec6& a, const Vec6& b, double step) {
  Path out;
  out.samples = lineSamples(a, b, step);
  out.split = 0;
  return out;
}

// ---- path_grid / _timed ---------------------------------------------------------------------------
struct Grid {
  std::vector<double> s, T1, T2, rate, speed;
  long i_split = 0;
  Rows positions, q1, q2;
  size_t samples = 0;
  double length = 0, start[3], axis[3];
};
inline Grid pathGrid(const Model& m, const Path& path, bool posture_fk, size_t grid_points = 0) {
  const Rows& q = path.samples;
  std::vector<double> sigma{0.};
  double acc = 0.;
  for (size_t i = 0; i + 1 < q.size(); ++i) {
    double d[6];
    for (int j = 0; j < 6; ++j) d[j] = q[i + 1][j] - q[i][j];
    const double v = rowNorm(d, 6);
    if (v < 1e-12) throw Unavailable{"MERGE_REPEATED_SAMPLE"};
    acc = i == 0 ? v : acc + v;
    sigma.push_back(acc);
  }
  Grid g;
  const double at = sigma[size_t(path.split)], length = sigma.back();
  std::vector<double> flat;
  for (const auto& r : q)
    for (double v : r) flat.push_back(v);
  lin_retime_detail::CubicPPoly spline;
  const std::string e = lin_retime_detail::cubicSpline(sigma, flat, 6, spline);
  if (!e.empty()) throw Unavailable{e};
  size_t n = grid_points;
  if (n == 0) n = std::min<size_t>(8000, std::max<size_t>(800, 4 * q.size()));
  const std::vector<double> base = lin_retime_detail::linspace(0., length, n + 1);
  const double tol = 1e-9 * pyMax(1., length);
  for (double v : base)
    if (std::fabs(v - at) > tol) g.s.push_back(v);
  g.s.push_back(at);
  std::sort(g.s.begin(), g.s.end());
  n = g.s.size() - 1;
  g.i_split = long(std::find(g.s.begin(), g.s.end(), at) - g.s.begin());
  for (int k = 0; k < 3; ++k) { g.start[k] = path.line_start[k]; g.axis[k] = path.line_axis[k]; }
  g.rate.assign(n + 1, 0.); g.T1.assign(n + 1, 0.); g.T2.assign(n + 1, 0.); g.speed.assign(n + 1, 0.);
  if (g.i_split > 1) {
    const size_t mcount = size_t(g.i_split) + 1;
    std::vector<double> lo(mcount), hi(mcount), mid(mcount), all;
    for (size_t i = 0; i < mcount; ++i) {
      lo[i] = pyMax(g.s[i] - FK_STEP_RAD, 0.);   // np.maximum(at_-h, 0.)
      hi[i] = pyMin(g.s[i] + FK_STEP_RAD, length);
      if (std::isnan(g.s[i] - FK_STEP_RAD)) lo[i] = g.s[i] - FK_STEP_RAD;
      mid[i] = (lo[i] + hi[i]) / 2;
    }
    all.insert(all.end(), lo.begin(), lo.end());
    all.insert(all.end(), mid.begin(), mid.end());
    all.insert(all.end(), hi.begin(), hi.end());
    all.insert(all.end(), g.s.begin(), g.s.begin() + long(mcount));
    const Rows Q = evalRows(spline, all, 0);
    const auto T = posture_fk ? postureTcp(m, Q) : tcpPoses(m, Q);
    auto pos = [&](size_t i, int k) { return T[16 * i + 4 * k + 3]; };
    std::vector<double> d1(mcount * 3), d2(mcount * 3);
    for (size_t i = 0; i < mcount; ++i) {
      const double h = hi[i] - lo[i];
      const double h2 = h * h;
      for (int k = 0; k < 3; ++k) {
        const double plo = pos(i, k), pmid = pos(mcount + i, k), phi = pos(2 * mcount + i, k);
        d1[3 * i + k] = (phi - plo) / h;
        d2[3 * i + k] = (4 * ((phi - 2 * pmid) + plo)) / h2;
      }
      g.T1[i] = gemv3(&d1[3 * i], g.axis);
      g.T2[i] = gemv3(&d2[3 * i], g.axis);
      g.speed[i] = rowNorm(&d1[3 * i], 3);
    }
    std::vector<double> turn(size_t(g.i_split)), midpoints(size_t(g.i_split)), fp(size_t(g.i_split));
    const size_t pose0 = 3 * mcount;
    for (size_t k = 0; k < size_t(g.i_split); ++k) {
      turn[k] = lin_retime_detail::rotationAngle(&T[16 * (pose0 + k)], &T[16 * (pose0 + k + 1)]);
      midpoints[k] = (g.s[k] + g.s[k + 1]) / 2;
      fp[k] = turn[k] / (g.s[k + 1] - g.s[k]);
    }
    const std::vector<double> at_(g.s.begin(), g.s.begin() + long(mcount));
    const std::vector<double> r = interp(at_, midpoints, fp);
    for (size_t i = 0; i < mcount; ++i) g.rate[i] = r[i];
  }
  g.positions = evalRows(spline, g.s, 0);
  g.q1 = evalRows(spline, g.s, 1);
  g.q2 = evalRows(spline, g.s, 2);
  g.samples = q.size();
  g.length = length;
  return g;
}

struct Knot {
  double t;
  Vec6 q, v, a;
};
struct Timed {
  std::vector<Knot> points;
  double duration_s = 0, split_time_s = 0, speed_at_turn = 0;
  long split_knot = 0;
  std::vector<long> index;
};
inline Timed timed(const Grid& g, const double* velocity, const double* acceleration, double vc, double ac, double wc, double vf,
                   double af) {
  if (!(vc > 0 && ac > 0 && wc > 0)) throw Unavailable{"MERGE_INVALID_CARTESIAN_LIMITS"};
  const size_t n1 = g.s.size(), n = n1 - 1;
  const double inf = std::numeric_limits<double>::infinity();
  double vmax[7], amax[7];
  for (int j = 0; j < 6; ++j) { vmax[j] = velocity[j] * vf; amax[j] = acceleration[j] * af; }
  vmax[6] = vc; amax[6] = ac;
  std::vector<double> xcap(n1), Q1(n1 * 7), Q2(n1 * 7);
  for (size_t i = 0; i < n1; ++i) {
    double a = inf, b = inf;
    if (g.rate[i] > 1e-12) { const double w = wc / pyMax(g.rate[i], 1e-12); a = w * w; }
    if (g.speed[i] > 1e-12) { const double w = vc / pyMax(g.speed[i], 1e-12); b = w * w; }
    xcap[i] = (std::isnan(a) || std::isnan(b)) ? std::nan("") : (b < a ? b : a);   // np.minimum
    for (int j = 0; j < 6; ++j) { Q1[i * 7 + j] = g.q1[i][j]; Q2[i * 7 + j] = g.q2[i][j]; }
    Q1[i * 7 + 6] = g.T1[i]; Q2[i * 7 + 6] = g.T2[i];
  }
  std::vector<double> t(n1), x(n1), u(n1);
  const int status = toppCore(g.s.data(), n1, 7, Q1.data(), Q2.data(), vmax, amax, xcap.data(), t.data(), x.data(), u.data());
  if (status == TOPP_UNBOUNDED_SPEED) throw Unavailable{"MERGE_UNBOUNDED_SPEED"};
  if (status == TOPP_STALLED) throw Unavailable{"MERGE_TIMING_STALLED"};
  Timed out;
  std::vector<Vec6> v(n1), a(n1);
  for (size_t i = 0; i < n1; ++i) {
    const double xi = std::isnan(x[i]) ? x[i] : (x[i] > 0. ? x[i] : (x[i] < 0. ? 0. : x[i]));
    const double root = std::sqrt(xi);
    for (int j = 0; j < 6; ++j) {
      v[i][j] = g.q1[i][j] * root;
      a[i][j] = g.q2[i][j] * x[i] + g.q1[i][j] * u[i];
    }
  }
  v[0].fill(0.); v[n].fill(0.); a[0].fill(0.); a[n].fill(0.);
  const long by_time = long(std::ceil(t[n] / KNOT_DT_S));
  const long want = std::max<long>(std::max<long>(long(g.samples / 2), 100), by_time);
  const size_t count = size_t(std::min<long>(long(n1), want));
  std::vector<long> index;
  for (double w : lin_retime_detail::linspace(0., double(n), count)) index.push_back(long(std::nearbyint(w)));
  index.push_back(0); index.push_back(long(n)); index.push_back(g.i_split);
  std::sort(index.begin(), index.end());
  index.erase(std::unique(index.begin(), index.end()), index.end());
  for (long i : index) out.points.push_back(Knot{t[size_t(i)], g.positions[size_t(i)], v[size_t(i)], a[size_t(i)]});
  out.split_knot = long(std::find(index.begin(), index.end(), g.i_split) - index.begin());
  out.duration_s = t[n];
  out.split_time_s = t[size_t(g.i_split)];
  out.speed_at_turn = norm1(v[size_t(g.i_split)].data(), 6);
  out.index = index;
  return out;
}

// ---- interpolation_peaks: scipy BPoly.from_derivatives, evaluate_bernstein (nu = 1, 2) ---------
inline double cephesPoch(double a, double m) {
  double r = 1.0;
  while (m >= 1.0) {
    if (a + m == 1) break;
    m -= 1.0;
    r *= (a + m);
    if (!std::isfinite(r) || r == 0) break;
  }
  return r;  // integer m only (the reference's case)
}
inline double binomSmall(int n, int k) {
  // scipy.special.binom for small non-negative integers (exact values)
  double r = 1.;
  for (int i = 1; i <= k; ++i) r = r * double(n - k + i) / double(i);
  return r;
}
inline double bpoly1(double s, const double* c, int k) {
  const double s1 = 1. - s;
  if (k == 0) return c[0];
  if (k == 1) return c[0] * s1 + c[1] * s;
  if (k == 2) return c[0] * s1 * s1 + c[1] * 2. * s1 * s + c[2] * s * s;
  if (k == 3) return c[0] * s1 * s1 * s1 + c[1] * 3. * s1 * s1 * s + c[2] * 3. * s1 * s * s + c[3] * s * s * s;
  double res = 0., comb = 1.;
  for (int j = 0; j <= k; ++j) {
    res += comb * std::pow(s, double(j)) * std::pow(s1, double(k - j)) * c[j];
    comb *= 1. * (k - j) / (j + 1.);
  }
  return res;
}
inline double bpoly1Deriv(double s, const double* c, int kk, int nu) {
  // kk = c.shape[0] - 1
  double poch = 1.;
  for (int a = 0; a < nu; ++a) poch *= kk - a;
  double wrk[16];
  for (int a = 0; a < kk - nu + 1; ++a) {
    double term = 0., comb = 1.;
    for (int j = 0; j <= nu; ++j) {
      const int e = j + nu;
      const long sign = (e % 2 == 0) ? 1 : -1;
      term += c[j + a] * double(sign) * comb;
      comb *= 1. * (nu - j) / (j + 1);
    }
    wrk[a] = term * poch;
  }
  return bpoly1(s, wrk, kk - nu);
}
// (peak |v| / v_limit, peak |a| / a_limit) of the quintic Hermite through the knots
inline std::pair<double, double> interpolationPeaks(const std::vector<Knot>& pts, const double* velocity, const double* acceleration,
                                                    int per_interval = 12) {
  const size_t m = pts.size() - 1;
  // coefficients per interval: 6 x 6 (coefficient index x joint)
  std::vector<std::array<std::array<double, 6>, 6>> C(m);
  for (size_t i = 0; i < m; ++i) {
    const double xa = pts[i].t, xb = pts[i + 1].t;
    const double dx = xb - xa;
    const Vec6* ya[3] = {&pts[i].q, &pts[i].v, &pts[i].a};
    const Vec6* yb[3] = {&pts[i + 1].q, &pts[i + 1].v, &pts[i + 1].a};
    auto& c = C[i];
    const int n = 6;
    for (int q = 0; q < 3; ++q) {
      const double poch = cephesPoch(double(n - q), double(q));
      const double pw = std::pow(dx, double(q));
      for (int j = 0; j < 6; ++j) c[q][j] = ((*ya[q])[j] / poch) * pw;
      for (int jj = 0; jj < q; ++jj) {
        const double f = double(((jj + q) % 2 == 0) ? 1 : -1) * binomSmall(q, jj);
        for (int j = 0; j < 6; ++j) c[q][j] = c[q][j] - f * c[jj][j];
      }
    }
    for (int q = 0; q < 3; ++q) {
      const double poch = cephesPoch(double(n - q), double(q));
      const double pw = std::pow(dx, double(q));
      const double sign = (q % 2 == 0) ? 1. : -1.;
      for (int j = 0; j < 6; ++j) c[5 - q][j] = (((*yb[q])[j] / poch) * sign) * pw;
      for (int jj = 0; jj < q; ++jj) {
        const double f = double(((jj + 1) % 2 == 0) ? 1 : -1) * binomSmall(q, jj + 1);
        const int src = 6 - q + jj;   // c[-q+j]
        for (int j = 0; j < 6; ++j) c[5 - q][j] = c[5 - q][j] - f * c[src][j];
      }
    }
  }
  std::vector<double> x(pts.size());
  for (size_t i = 0; i < pts.size(); ++i) x[i] = pts[i].t;
  std::vector<double> ts(x);
  const std::vector<double> lin = lin_retime_detail::linspace(0., 1., size_t(per_interval + 1));
  for (size_t i = 0; i < m; ++i) {
    const double dt = x[i + 1] - x[i];
    for (int j = 1; j < per_interval; ++j) ts.push_back(x[i] + dt * lin[size_t(j)]);
  }
  double pv = 0., pa = 0.;
  bool firstv = true, firsta = true, nanv = false, nana = false;
  lin_retime_detail::CubicPPoly finder;
  finder.x = x;
  for (int nu = 1; nu <= 2; ++nu) {
    for (double xv : ts) {
      const size_t i = finder.interval(xv);
      const double ds = x[i + 1] - x[i];
      const double ds_nu = std::pow(ds, double(nu));
      const double s = (xv - x[i]) / ds;
      for (int j = 0; j < 6; ++j) {
        double col[6];
        for (int k = 0; k < 6; ++k) col[k] = C[i][k][j];
        const double val = bpoly1Deriv(s, col, 5, nu) / ds_nu;
        const double r = std::fabs(val) / (nu == 1 ? velocity[j] : acceleration[j]);
        double& peak = nu == 1 ? pv : pa;
        bool& first = nu == 1 ? firstv : firsta;
        bool& nan = nu == 1 ? nanv : nana;
        if (std::isnan(r)) nan = true;          // np.max propagates NaN
        else if (first || r > peak) peak = r;
        first = false;
      }
    }
  }
  if (nanv) pv = std::nan("");
  if (nana) pa = std::nan("");
  return {pv, pa};
}

// ---- retime / joined_at_rest ----------------------------------------------------------------------
struct Retimed {
  Timed timed;
  long i_split = 0;
  size_t grid_points = 0;
  double fraction = 0, velocity_fraction = 0, acceleration_fraction = 0, length = 0;
  bool has_deviation = false;
  double deviation = 0;
  std::vector<std::array<double, 5>> tries;  // vf, af, duration, pv, pa
};
inline Retimed retime(const Model& m, const Path& path, bool posture_fk, const double* velocity, const double* acceleration, double vc,
                      double ac, double wc, double fraction, size_t grid_points = 0, double target = .97, int rounds = 4) {
  const Grid g = pathGrid(m, path, posture_fk, grid_points);
  double vf = fraction, af = fraction;
  Retimed out;
  for (int r = 0; r < rounds; ++r) {
    out.timed = timed(g, velocity, acceleration, vc, ac, wc, vf, af);
    const auto peaks = interpolationPeaks(out.timed.points, velocity, acceleration);
    out.tries.push_back({vf, af, out.timed.duration_s, peaks.first, peaks.second});
    if (peaks.second <= target + 1e-6 && peaks.first <= .995) break;
    if (peaks.second > target + 1e-6) af = af * (target - .005) / peaks.second;
    if (peaks.first > .995) vf = vf * .99 / peaks.first;
  }
  out.i_split = g.i_split;
  out.grid_points = g.s.size();
  out.fraction = fraction; out.velocity_fraction = vf; out.acceleration_fraction = af; out.length = g.length;
  if (g.i_split > 1) {
    Rows chosen;
    for (long i : out.timed.index)
      if (i <= g.i_split) chosen.push_back(g.positions[size_t(i)]);
    if (!chosen.empty()) {
      const auto poses = tcpPoses(m, chosen);
      for (size_t k = 0; k < chosen.size(); ++k) {
        double r[3];
        for (int z = 0; z < 3; ++z) r[z] = poses[16 * k + 4 * z + 3] - g.start[z];
        const double along = dotPlain(r, g.axis, 3);
        double w[3];
        for (int z = 0; z < 3; ++z) w[z] = r[z] - along * g.axis[z];
        const double dv = norm1(w, 3);
        if (!out.has_deviation || dv > out.deviation) out.deviation = dv;
        out.has_deviation = true;
      }
    }
  }
  return out;
}

}  // namespace lm
}  // namespace m710
