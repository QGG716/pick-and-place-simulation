// Box recovery kernels in C++ (round 4 task 2.2, user decision D12 2026-12-06): the inner RANSAC loop of
// geometry._visible_planes, bitwise identical to the numpy code it replaces.
//
// Python reference (src/unloading_sim/workbench/single_carton/geometry.py, _visible_planes), per outer
// iteration with the 180 triplets drawn by the same numpy Generator calls in the same order:
//
//     best = None
//     for _ in range(180):
//         a, b, c = fit[rng.choice(len(fit), 3, replace=False)]
//         n = np.cross(b-a, c-a); length = np.linalg.norm(n)
//         if length < 1e-9: continue
//         n /= length; inliers = abs((fit-a)@n) <= residual_m
//         if best is None or inliers.sum() > best.sum(): best = inliers
//
// numpy operations reproduced (checked bit for bit on this machine, and again by the start-up self-test of
// workbench/single_carton/perception_native.py, which refuses the library on any difference):
// - b-a, c-a, fit-a: elementwise subtraction;
// - np.cross of 3-vectors: cp0 = a1*b2 - a2*b1, cp1 = a2*b0 - a0*b2, cp2 = a0*b1 - a1*b0 (rounded products,
//   then the subtraction; numeric.py multiplies into the output and subtracts a temporary);
// - np.linalg.norm of a 1-D vector: sqrt(x.dot(x)), the dot a plain left-to-right sum of rounded products;
// - n /= length: three divisions;
// - (m x 3) @ (3,): fma(x2, n2, fma(x0, n0, x1*n1)) per row (numpy's matmul inner loop on this build);
// - abs(...) <= residual, then the count (integer sum) and "strictly greater" (the first best wins).
// Compiled with -ffp-contract=off so that no other product-sum is fused.
#pragma once
#include <cmath>
#include <cstdint>

namespace eco65_perception {

struct Plane {
  double a0, a1, a2, n0, n1, n2;
};

inline bool unit_normal(const double* a, const double* b, const double* c, Plane& p) {
  const double u0 = b[0] - a[0], u1 = b[1] - a[1], u2 = b[2] - a[2];
  const double v0 = c[0] - a[0], v1 = c[1] - a[1], v2 = c[2] - a[2];
  double n0 = u1 * v2; n0 -= u2 * v1;
  double n1 = u2 * v0; n1 -= u0 * v2;
  double n2 = u0 * v1; n2 -= u1 * v0;
  double sq = n0 * n0; sq += n1 * n1; sq += n2 * n2;
  const double length = std::sqrt(sq);
  if (length < 1e-9) return false;
  p.a0 = a[0]; p.a1 = a[1]; p.a2 = a[2];
  p.n0 = n0 / length; p.n1 = n1 / length; p.n2 = n2 / length;
  return true;
}

inline bool inlier(const double* x, const Plane& p, double residual) {
  const double f0 = x[0] - p.a0, f1 = x[1] - p.a1, f2 = x[2] - p.a2;
  const double d = std::fma(f2, p.n2, std::fma(f0, p.n0, f1 * p.n1));
  return std::fabs(d) <= residual;
}

// Returns the index of the best triplet (or -1 when every triplet is degenerate); writes its inlier mask
// (1/0 per point) to out_mask and its count to out_count.
inline int64_t ransac_best_plane(const double* fit, int64_t n, const int64_t* triplets, int64_t k, double residual,
                                 uint8_t* out_mask, int64_t* out_count) {
  int64_t best = -1, best_count = -1;
  Plane best_plane{};
  for (int64_t t = 0; t < k; ++t) {
    Plane p;
    const int64_t i = triplets[3 * t], j = triplets[3 * t + 1], l = triplets[3 * t + 2];
    if (i < 0 || j < 0 || l < 0 || i >= n || j >= n || l >= n) return -2;
    if (!unit_normal(fit + 3 * i, fit + 3 * j, fit + 3 * l, p)) continue;
    int64_t count = 0;
    for (int64_t r = 0; r < n; ++r) count += inlier(fit + 3 * r, p, residual) ? 1 : 0;
    if (best < 0 || count > best_count) { best = t; best_count = count; best_plane = p; }
  }
  if (best >= 0)
    for (int64_t r = 0; r < n; ++r) out_mask[r] = inlier(fit + 3 * r, best_plane, residual) ? 1 : 0;
  *out_count = best_count;
  return best;
}

}  // namespace eco65_perception
