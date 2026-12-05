// C ABI of the planning kernels moved to C++ for the Python flow (task 2026-12-03
// step 5e / planning-2s step 3; user decision 2026-12-05). Same rule as
// prepare_capi.cpp (user decision C 2026-11-23): Python and the in-process
// candidate loop call one C++ implementation. No ROS, MoveIt or global state;
// ctypes releases the interpreter lock during a call. Never throws.
#include "payload_clearance.h"
#include "topp.h"
#include "reach_over.h"
#include <exception>

extern "C" {
// poses: n x 16 row-major 4x4; size[3]; boxes: m x 8 x 3 corners (payload_clearance.box_corners order).
// out_best: minimum checked distance (inf when none); out_index: [box, state, checked]. Returns 0, or 1 on failure.
int m710_payload_layout_check(const double* poses, size_t n, const double* size, const double* boxes, size_t m,
                              double threshold, double step, double* out_best, long* out_index) {
  try {
    std::vector<Eigen::Matrix4d> P(n);
    for (size_t i = 0; i < n; ++i)
      for (int r = 0; r < 4; ++r) for (int c = 0; c < 4; ++c) P[i](r, c) = poses[16 * i + 4 * r + c];
    std::vector<m710::LayoutBox> L(m);
    for (size_t b = 0; b < m; ++b) {
      for (int k = 0; k < 8; ++k) L[b].corners[k] = Eigen::Vector3d(boxes[24 * b + 3 * k], boxes[24 * b + 3 * k + 1], boxes[24 * b + 3 * k + 2]);
      L[b].lo = L[b].corners[0]; L[b].hi = L[b].corners[0];
      for (int k = 1; k < 8; ++k) { L[b].lo = L[b].lo.cwiseMin(L[b].corners[k]); L[b].hi = L[b].hi.cwiseMax(L[b].corners[k]); }
    }
    const m710::PayloadLayoutResult r = m710::payloadLayoutCheck(P, Eigen::Vector3d(size[0], size[1], size[2]), L, threshold, step);
    *out_best = r.best; out_index[0] = r.box; out_index[1] = r.state; out_index[2] = r.checked;
    return 0;
  } catch (...) {
    return 1;
  }
}
// Time-optimal parametrisation core (topp.h): s n1; Q1, Q2 n1 x m; vmax, amax m; xcap n1;
// outputs t, x, u n1 each. Returns the ToppStatus (0 ok, 2 unbounded speed, 3 stalled), or 1 on failure.
int m710_topp(const double* s, size_t n1, size_t m, const double* Q1, const double* Q2, const double* vmax, const double* amax,
              const double* xcap, double* t, double* x, double* u) {
  try {
    if (n1 < 2 || m < 1) return 1;
    return m710::toppCore(s, n1, m, Q1, Q2, vmax, amax, xcap, t, x, u);
  } catch (...) {
    return 1;
  }
}
// Arm-facing check (reach_over.h): base 4x4, origins 6 x 4x4 (row-major), axes 6 x 3, states n x 6.
// out_index: [first state above 90 deg or -1]; out_values: [its angle deg, max angle deg, its wrist radius m].
int m710_reach_over(const double* base, const double* origins, const double* axes, const double* states, size_t n,
                    double min_radius, long* out_index, double* out_values) {
  try {
    auto mat = [](const double* p) { Eigen::Matrix4d M; for (int r = 0; r < 4; ++r) for (int c = 0; c < 4; ++c) M(r, c) = p[4 * r + c]; return M; };
    std::array<Eigen::Matrix4d, 6> O; std::array<Eigen::Vector3d, 6> A;
    for (int i = 0; i < 6; ++i) { O[i] = mat(origins + 16 * i); A[i] = Eigen::Vector3d(axes[3 * i], axes[3 * i + 1], axes[3 * i + 2]); }
    const m710::ReachOverResult r = m710::reachOver(mat(base), O, A, states, n, min_radius);
    out_index[0] = r.index; out_values[0] = r.angle; out_values[1] = r.max_angle; out_values[2] = r.wrist_radius;
    return 0;
  } catch (...) {
    return 1;
  }
}
// Interface version (additive: a version only adds functions; a changed signature gets a new
// name). Callers refuse a lower version. 2: m710_topp, 3: m710_reach_over (2026-12-05).
int m710_kernels_abi_version() { return 3; }
}
