// Box recovery kernel in C++ (round 4 task 2.2, user decision D12 2026-12-06): the whole-image part of
// measured_envelope.plane_free_witnesses, bitwise identical to the numpy code.
//
// Python reference (src/unloading_sim/workbench/single_carton/measured_envelope.py), p = points (H, W, 3):
//   valid = isfinite(p).all(-1) & (p[...,2] > .1) & (p[...,2] < 3.)
//   denominator = (p@normal)/p[...,2];  z = s/denominator   (s = on_face@normal, computed in Python)
//   query = p*(z/p[...,2])[...,None]
//   free = valid & (z > .1) & (abs(denominator) > 1e-8) & (p[...,2] > z + margin/abs(denominator) + margin)
//   free = cv2.erode(free, ones((2g+1, 2g+1)), BORDER_CONSTANT, 0)
//   query = where(isfinite(query).all(-1), query, 0.);  local = (query - t)@R
//   per in-plane axis a and sign s (the strip / edge thresholds computed in Python):
//     use = free & (local[...,o] > strip_lo) & (local[...,o] < strip_hi) & (local[...,a] < edge if s<0 else > edge)
//     first argmax (s<0) / argmin (s>0) of local[use, a] in row-major order; its pixel, value, z, local, count
// numpy kernels reproduced (measured on this machine for H x W images with W > 1, checked again by the start-up
// self-test of perception_native.py at the field image size):
//   (H,W,3)@(3,)   -> fma(x2, n2, fma(x0, n0, x1*n1))
//   (H,W,3)@(3,3)  -> o = x0*R0j; o = fma(x1, R1j, o); o = fma(x2, R2j, o)   (ascending FMA chain)
// Everything else is elementwise IEEE arithmetic in the order written. Compiled with -ffp-contract=off.
#pragma once
#include <cmath>
#include <cstdint>
#include <vector>

namespace eco65_perception {

struct WitnessQuery {
  int32_t axis, other, sign;   // in-plane axis, the other in-plane axis, -1 / +1
  double strip_lo, strip_hi, edge;
};

struct WitnessResult {
  int64_t count;               // use.sum()
  int32_t found, y, x;
  double value, z, local0, local1, local2;
};

inline void plane_free_witnesses(const double* p, int64_t H, int64_t W, const double* normal, double s, double margin,
                                 int32_t guard, const double* t, const double* R, const WitnessQuery* queries, int32_t nq,
                                 WitnessResult* results) {
  const int64_t N = H * W;
  std::vector<uint8_t> free0(N), free1(N);
  std::vector<double> z(N), local(3 * N);
  for (int64_t i = 0; i < N; ++i) {
    const double x0 = p[3 * i], x1 = p[3 * i + 1], x2 = p[3 * i + 2];
    const bool valid = std::isfinite(x0) && std::isfinite(x1) && std::isfinite(x2) && x2 > .1 && x2 < 3.;
    const double dot = std::fma(x2, normal[2], std::fma(x0, normal[0], x1 * normal[1]));
    const double den = dot / x2;
    const double zi = s / den;
    z[i] = zi;
    const double f = zi / x2;
    double q0 = x0 * f, q1 = x1 * f, q2 = x2 * f;
    const double aden = std::fabs(den);
    double bound = zi + margin / aden; bound = bound + margin;
    free0[i] = (valid && zi > .1 && aden > 1e-8 && x2 > bound) ? 1 : 0;
    if (!(std::isfinite(q0) && std::isfinite(q1) && std::isfinite(q2))) { q0 = 0.; q1 = 0.; q2 = 0.; }
    const double d0 = q0 - t[0], d1 = q1 - t[1], d2 = q2 - t[2];
    for (int j = 0; j < 3; ++j) {
      double o = d0 * R[0 * 3 + j];
      o = std::fma(d1, R[1 * 3 + j], o);
      o = std::fma(d2, R[2 * 3 + j], o);
      local[3 * i + j] = o;
    }
  }
  // Binary erosion with a (2g+1) square and a zero border: rows, then columns.
  for (int64_t y = 0; y < H; ++y)
    for (int64_t x = 0; x < W; ++x) {
      uint8_t v = 1;
      for (int64_t k = x - guard; k <= x + guard && v; ++k) v = (k >= 0 && k < W) ? free0[y * W + k] : 0;
      free1[y * W + x] = v;
    }
  for (int64_t y = 0; y < H; ++y)
    for (int64_t x = 0; x < W; ++x) {
      uint8_t v = 1;
      for (int64_t k = y - guard; k <= y + guard && v; ++k) v = (k >= 0 && k < H) ? free1[k * W + x] : 0;
      free0[y * W + x] = v;
    }
  for (int32_t qn = 0; qn < nq; ++qn) {
    const WitnessQuery& q = queries[qn];
    WitnessResult r{0, 0, -1, -1, 0., 0., 0., 0., 0.};
    int64_t best = -1; double best_value = 0.;
    for (int64_t i = 0; i < N; ++i) {
      if (!free0[i]) continue;
      const double lo = local[3 * i + q.other], la = local[3 * i + q.axis];
      if (!(lo > q.strip_lo && lo < q.strip_hi)) continue;
      if (!(q.sign < 0 ? la < q.edge : la > q.edge)) continue;
      ++r.count;
      if (best < 0 || (q.sign < 0 ? la > best_value : la < best_value)) { best = i; best_value = la; }
    }
    if (best >= 0) {
      r.found = 1; r.y = (int32_t)(best / W); r.x = (int32_t)(best % W); r.value = best_value; r.z = z[best];
      r.local0 = local[3 * best]; r.local1 = local[3 * best + 1]; r.local2 = local[3 * best + 2];
    }
    results[qn] = r;
  }
}

}  // namespace eco65_perception
