// Arm-facing check along a path (task 2026-12-03 step 5e, planning-2s step 3, third
// kernel; user decision 2026-12-05 "这两条都做").
//
// Port of workbench/single_carton/posture.py reach_over_violation() with its
// _batch_transforms() chain (posture_preference.arm_facing=FRONT_ONLY, user
// 2026-11-28): per state the source-URDF chain T = T @ origin_i @ R_i with
// R_i = I + sin(q_i) K + (1 - cos(q_i)) K^2 (K: the unit joint axis), the
// arm front = (link_1 @ origin_2).xy - link_1.xy, the wrist = frame_5.xy -
// link_1.xy, the facing angle = degrees(arccos(clip(cos))) set to 0 where the
// front is shorter than 1e-6 m or the wrist radius below the configured
// minimum; the first state above 90 deg and the largest angle. Same formula
// and operation order; values agree with numpy to rounding (matrix products
// may sum in another order), so only a state within rounding of exactly
// 90 deg could be decided differently (tools/check_native_kernels.py).
// Header only, no ROS/MoveIt.
#pragma once
#include <Eigen/Dense>
#include <array>
#include <cmath>

namespace m710 {

struct ReachOverResult {
  long index = -1;            // first state above 90 deg, -1: none
  double angle = 0.;          // its facing angle (deg)
  double max_angle = 0.;      // largest facing angle over the path (deg)
  double wrist_radius = 0.;   // its wrist radius (m)
};

inline ReachOverResult reachOver(const Eigen::Matrix4d& base, const std::array<Eigen::Matrix4d, 6>& origins,
                                 const std::array<Eigen::Vector3d, 6>& axes, const double* Q, size_t n, double minRadius) {
  ReachOverResult r;
  std::array<Eigen::Matrix3d, 6> K, KK;
  for (int i = 0; i < 6; ++i) {
    const Eigen::Vector3d k = axes[i] / axes[i].norm();
    K[i] << 0, -k[2], k[1], k[2], 0, -k[0], -k[1], k[0], 0;
    KK[i] = K[i] * K[i];
  }
  bool first = true;
  for (size_t p = 0; p < n; ++p) {
    Eigen::Matrix4d T = base, link1, frame4;
    for (int i = 0; i < 6; ++i) {
      const double s = std::sin(Q[6 * p + i]), c = std::cos(Q[6 * p + i]);
      Eigen::Matrix4d R = Eigen::Matrix4d::Zero();
      R.block<3, 3>(0, 0) = Eigen::Matrix3d::Identity() + s * K[i] + (1 - c) * KK[i];
      R(3, 3) = 1.;
      T = (T * origins[i]) * R;
      if (i == 0) link1 = T;
      if (i == 4) frame4 = T;
    }
    const Eigen::Matrix4d shoulderT = link1 * origins[1];
    const Eigen::Vector2d front = shoulderT.block<2, 1>(0, 3) - link1.block<2, 1>(0, 3);
    const Eigen::Vector2d wrist = frame4.block<2, 1>(0, 3) - link1.block<2, 1>(0, 3);
    const double nf = front.norm(), nw = wrist.norm();
    const double cosv = (front[0] * wrist[0] + front[1] * wrist[1]) / std::fmax(nf * nw, 1e-12);
    double angle = std::acos(std::fmin(std::fmax(cosv, -1.), 1.)) * (180.0 / M_PI);
    if (nf < 1e-6 || nw < minRadius) angle = 0.;
    if (first || angle > r.max_angle) r.max_angle = angle;
    first = false;
    if (r.index < 0 && angle > 90.) { r.index = long(p); r.angle = angle; r.wrist_radius = nw; }
  }
  return r;
}

}  // namespace m710
