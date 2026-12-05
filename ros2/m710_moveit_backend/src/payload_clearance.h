// Carried-carton clearance to the registered site layout (task 2026-12-03 step 5e,
// planning-2s step 3, first kernel; user decision 2026-12-05 "这两条都做").
//
// Line-by-line port of workbench/single_carton/payload_clearance.py check():
// the same corner order, 1 mm corner-displacement skip rule (last state always
// checked), AABB pre-test against min(best, threshold + 0.05 m), GJK with the
// same simplex enumeration, tolerances and first-index ties. Header only, no
// ROS/MoveIt: the in-process candidate loop and the ctypes C API
// (kernels_capi.cpp) include this one implementation. It agrees with the
// Python code to rounding (LU solves/determinants), not bitwise;
// tools/check_native_kernels.py records the differences.
#pragma once
#include <Eigen/Dense>
#include <array>
#include <cmath>
#include <limits>
#include <vector>

namespace m710 {

using Corners = std::array<Eigen::Vector3d, 8>;

inline Corners boxCorners(const Eigen::Matrix4d& T, const Eigen::Vector3d& size) {
  Corners c; const Eigen::Vector3d h = size / 2.;
  int n = 0;
  for (int i : {-1, 1}) for (int j : {-1, 1}) for (int k : {-1, 1}) {
    const Eigen::Vector3d s(i * h[0], j * h[1], k * h[2]);
    c[n++] = T.block<3, 3>(0, 0) * s + T.block<3, 1>(0, 3);
  }
  return c;
}

struct SimplexResult { Eigen::Vector3d x; std::vector<int> keep; };

inline SimplexResult closestOnSimplex(const std::vector<Eigen::Vector3d>& S) {
  const int n = int(S.size());
  if (n == 4) {
    Eigen::Matrix3d M; M.col(0) = S[1] - S[0]; M.col(1) = S[2] - S[0]; M.col(2) = S[3] - S[0];
    if (std::abs(M.determinant()) > 1e-18) {
      const Eigen::Vector3d lam = M.partialPivLu().solve(-S[0]);
      if ((lam.array() >= -1e-12).all() && lam.sum() <= 1 + 1e-12) return {Eigen::Vector3d::Zero(), {0, 1, 2, 3}};
    }
  }
  bool have = false; double bestD = 0; Eigen::Vector3d bestX = Eigen::Vector3d::Zero(); std::vector<int> bestIdx;
  for (int mask = 1; mask < (1 << n); ++mask) {
    std::vector<int> idx;
    for (int i = 0; i < n; ++i) if (mask >> i & 1) idx.push_back(i);
    if (idx.size() == 4) continue;
    Eigen::Vector3d x;
    if (idx.size() == 1) x = S[idx[0]];
    else {
      const int k = int(idx.size()) - 1;
      Eigen::MatrixXd D(3, k);
      for (int c = 0; c < k; ++c) D.col(c) = S[idx[c + 1]] - S[idx[0]];
      const Eigen::MatrixXd G = D.transpose() * D;
      if (std::abs(G.determinant()) < 1e-18) continue;
      const Eigen::VectorXd wp = G.partialPivLu().solve(-D.transpose() * S[idx[0]]);
      bool negative = 1 - wp.sum() < -1e-12;
      for (int c = 0; c < k; ++c) negative = negative || wp[c] < -1e-12;
      if (negative) continue;
      x = S[idx[0]] + D * wp;
    }
    const double d = x.dot(x);
    if (!have || d < bestD - 1e-18) { have = true; bestD = d; bestX = x; bestIdx = idx; }
  }
  return {bestX, bestIdx};
}

template <class A, class B>
double convexDistance(const A& a, const B& b, int maxIter = 64) {
  auto argmax = [](const auto& P, const Eigen::Vector3d& d) {
    int best = 0; double value = P[0].dot(d);
    for (int i = 1; i < int(P.size()); ++i) { const double v = P[i].dot(d); if (v > value) { value = v; best = i; } }
    return best;
  };
  auto support = [&](const Eigen::Vector3d& d) -> Eigen::Vector3d { return a[argmax(a, d)] - b[argmax(b, -d)]; };
  Eigen::Vector3d v = a[0] - b[0];
  std::vector<Eigen::Vector3d> S{v};
  for (int it = 0; it < maxIter; ++it) {
    if (v.dot(v) < 1e-24) return 0.;
    const Eigen::Vector3d w = support(-v);
    if (v.dot(v) - v.dot(w) <= 1e-12 * std::max(1., v.dot(v))) return v.norm();
    S.push_back(w);
    const SimplexResult r = closestOnSimplex(S);
    v = r.x;
    std::vector<Eigen::Vector3d> kept; for (int i : r.keep) kept.push_back(S[i]);
    S = kept;
    if (S.size() == 4 && v.dot(v) < 1e-24) return 0.;
  }
  return v.norm();
}

struct LayoutBox { Corners corners; Eigen::Vector3d lo, hi; };

struct PayloadLayoutResult {
  double best = std::numeric_limits<double>::infinity();   // minimum checked GJK distance (inf: none)
  long box = -1, state = -1, checked = 0;
};

// poses: n carried-envelope world poses; layout: the site_layout_cad boxes (corners).
inline PayloadLayoutResult payloadLayoutCheck(const std::vector<Eigen::Matrix4d>& poses, const Eigen::Vector3d& size,
                                              const std::vector<LayoutBox>& layout, double threshold, double step) {
  PayloadLayoutResult r;
  if (layout.empty() || poses.empty()) return r;
  const size_t n = poses.size(); bool haveLast = false; Corners last;
  for (size_t i = 0; i < n; ++i) {
    const Corners c = boxCorners(poses[i], size);
    if (haveLast && i != n - 1) {
      double moved = 0;
      for (int k = 0; k < 8; ++k) moved = std::max(moved, (c[k] - last[k]).norm());
      if (moved < step) continue;
    }
    last = c; haveLast = true; ++r.checked;
    Eigen::Vector3d lo = c[0], hi = c[0];
    for (int k = 1; k < 8; ++k) { lo = lo.cwiseMin(c[k]); hi = hi.cwiseMax(c[k]); }
    for (size_t b = 0; b < layout.size(); ++b) {
      const Eigen::Vector3d g = (layout[b].lo - hi).cwiseMax(lo - layout[b].hi).cwiseMax(0.);
      if (g.norm() >= std::min(r.best, threshold + .05)) continue;
      const double d = convexDistance(c, layout[b].corners);
      if (d < r.best) { r.best = d; r.box = long(b); r.state = long(i); }
    }
  }
  return r;
}

}  // namespace m710
