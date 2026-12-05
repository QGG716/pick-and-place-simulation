// C ABI of the planning kernels moved to C++ for the Python flow (task 2026-12-03
// step 5e / planning-2s step 3; user decision 2026-12-05). Same rule as
// prepare_capi.cpp (user decision C 2026-11-23): Python and the in-process
// candidate loop call one C++ implementation. No ROS, MoveIt or global state;
// ctypes releases the interpreter lock during a call. Never throws.
#include "payload_clearance.h"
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
// Interface version: callers refuse any other.
int m710_kernels_abi_version() { return 1; }
}
