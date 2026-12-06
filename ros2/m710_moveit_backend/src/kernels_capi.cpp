// C ABI of the planning kernels moved to C++ for the Python flow (task 2026-12-03
// step 5e / planning-2s step 3; user decision 2026-12-05). Same rule as
// prepare_capi.cpp (user decision C 2026-11-23): Python and the in-process
// candidate loop call one C++ implementation. No ROS, MoveIt or global state;
// ctypes releases the interpreter lock during a call. Never throws.
#include <cstring>
#include "payload_clearance.h"
#include "topp.h"
#include "reach_over.h"
#include "tcp_fk.h"
#include "lin_retime.h"
#include <vector>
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
// Task TCP poses on the source URDF chain (tcp_fk.h): base 4x4; per joint origin 4x4, state index
// (-1 none), normalised axis 3, type (0 fixed, 1 revolute, 2 prismatic), child-is-link_6 flag;
// world_from_base 4x4, tool 4x4; states n x 6; out n x 16. Returns 0, or 1 on failure.
int m710_tcp_poses(const double* base, size_t joint_count, const double* origins, const long* q_index, const double* axes,
                   const int* types, const int* link6, const double* world, const double* tool, const double* states, size_t n,
                   double* out) {
  try {
    std::vector<m710::FkJoint> J(joint_count);
    for (size_t j = 0; j < joint_count; ++j) {
      for (int k = 0; k < 16; ++k) J[j].origin[k] = origins[16 * j + k];
      for (int k = 0; k < 3; ++k) J[j].axis[k] = axes[3 * j + k];
      J[j].q_index = q_index[j]; J[j].type = types[j]; J[j].link6 = link6[j] != 0;
      if (J[j].q_index > 5 || (J[j].type != m710::FK_FIXED && J[j].type != m710::FK_REVOLUTE && J[j].type != m710::FK_PRISMATIC)) return 1;
    }
    return m710::tcpPoses(base, J.data(), joint_count, world, tool, states, n, out) ? 0 : 1;
  } catch (...) {
    return 1;
  }
}
// lin_retiming.retime (topp NATIVE_LIBRARY) in C++ (lin_retime.h), for the bitwise check of the
// in-process candidate lane against the Python reference. Chain as m710_tcp_poses; limits
// velocity/acceleration (6 each); cartesian = [velocity, acceleration, rotation]. Outputs up to
// ``capacity`` knots: t (capacity), q/v/a (capacity x 6); scalars = [grid_points, knots,
// duration_s, path_length_m, knot_max_line_deviation_m]; error = the reason ("" on success,
// LIN_RETIME_..., RETIME_DELEGATED_TO_PYTHON or ERROR:...), at most error_size bytes. Returns 0,
// 1 for a bad chain, 2 when capacity is too small.
int m710_lin_retime(const double* base, size_t joint_count, const double* origins, const long* q_index, const double* axes,
                    const int* types, const int* link6, const double* world, const double* tool, const double* waypoints,
                    size_t count, const double* velocity, const double* acceleration, const double* cartesian, double fraction,
                    size_t grid_points, size_t capacity, double* t, double* q, double* v, double* a, double* scalars,
                    char* error, size_t error_size) {
  try {
    std::vector<m710::FkJoint> J(joint_count);
    for (size_t j = 0; j < joint_count; ++j) {
      for (int k = 0; k < 16; ++k) J[j].origin[k] = origins[16 * j + k];
      for (int k = 0; k < 3; ++k) J[j].axis[k] = axes[3 * j + k];
      J[j].q_index = q_index[j]; J[j].type = types[j]; J[j].link6 = link6[j] != 0;
      if (J[j].q_index > 5 || (J[j].type != m710::FK_FIXED && J[j].type != m710::FK_REVOLUTE && J[j].type != m710::FK_PRISMATIC)) return 1;
    }
    m710::LinRetimeChain chain;
    chain.base = base; chain.joints = J.data(); chain.joint_count = joint_count; chain.world = world; chain.tool = tool;
    const m710::LinRetimeResult r = m710::linRetime(waypoints, count, chain, velocity, acceleration, cartesian[0], cartesian[1],
                                                    cartesian[2], fraction, grid_points);
    const size_t len = std::min(error_size ? error_size - 1 : 0, r.error.size());
    if (error_size) { std::memcpy(error, r.error.data(), len); error[len] = 0; }
    scalars[0] = double(r.grid_points); scalars[1] = double(r.knots); scalars[2] = r.duration_s; scalars[3] = r.path_length_m;
    scalars[4] = r.deviation_m;
    if (!r.error.empty()) return 0;
    if (r.knots > capacity) return 2;
    std::memcpy(t, r.t.data(), sizeof(double) * r.knots);
    std::memcpy(q, r.q.data(), sizeof(double) * r.knots * 6);
    std::memcpy(v, r.v.data(), sizeof(double) * r.knots * 6);
    std::memcpy(a, r.a.data(), sizeof(double) * r.knots * 6);
    return 0;
  } catch (...) {
    return 1;
  }
}
// Interface version (additive: a version only adds functions; a changed signature gets a new
// name). Callers refuse a lower version. 2: m710_topp, 3: m710_reach_over (2026-12-05),
// 4: m710_tcp_poses (2026-12-05, round 2 section 4 step 1, decision D8), 5: m710_lin_retime
// (2026-12-06, the in-process candidate lane), 6: m710_lane_json / m710_lane_free (lane_capi.cpp,
// loaded_merge.h, slice DETACH_TRANSFER).
int m710_kernels_abi_version() { return 6; }
}
