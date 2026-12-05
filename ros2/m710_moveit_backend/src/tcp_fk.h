// Task TCP forward kinematics on the source URDF chain (round 2, task 2026-12-05 section 4
// step 1; user decision D8 2026-12-05 "一是三处直接做C++": the LIN retime's per-point
// forward kinematics in C++).
//
// Port of CoordinateModel.tcp / holding_capacity.tcp_batch (workbench/coordinates.py,
// robot.py named_link_frames and _axis_angle_transform): T = base; per chain joint
// T = T @ origin, then T = T @ R(axis, q) for an active joint; link_6 is T after the
// joint whose child is link_6; tcp = (world_from_base @ link_6) @ tool.
// Bitwise identity with numpy on the field PC:
// - numpy's float64 4x4 matmul (2-D and stacked, OpenBLAS) equals, element by element,
//   s = a0*b0; s = fma(a1,b1,s); s = fma(a2,b2,s); s = fma(a3,b3,s) (checked on 24000 2-D
//   and 15000 stacked/broadcast products, docs/evidence/20261205_round2/4_1_step1);
// - the rotation entries are numpy's elementwise expressions, left to right, one rounding
//   per operation (compile with -ffp-contract=off); cos/sin are glibc's separate cos and sin
//   (numpy equal on 200000 values) - compile with -fno-builtin-sin -fno-builtin-cos, or GCC
//   merges them into one sincos call, which differs in about 1 % of the states;
// - the axis is the caller's normalised axis (axis / np.linalg.norm(axis), done in Python).
// The Python side runs a bitwise self-test against CoordinateModel.tcp before first use
// and fails closed on any difference (native_kernels.tcp_poses).
// Header only, no ROS/MoveIt: the in-process candidate loop and the ctypes C API
// (kernels_capi.cpp) include this one implementation.
#pragma once
#include <cmath>
#include <cstddef>

namespace m710 {

enum FkJointType { FK_FIXED = 0, FK_REVOLUTE = 1, FK_PRISMATIC = 2 };

struct FkJoint {
  double origin[16];   // row-major 4x4
  long q_index;        // index into the 6-vector state, or -1 for a joint without a state value
  double axis[3];      // normalised by the caller
  int type;            // FkJointType
  bool link6;          // this joint's child is link_6
};

// C = A @ B, row-major 4x4, numpy/OpenBLAS order (see above). C must not alias A or B.
inline void fkMatmul4(const double* A, const double* B, double* C) {
  for (int i = 0; i < 4; ++i)
    for (int j = 0; j < 4; ++j) {
      double s = A[4 * i] * B[j];
      s = std::fma(A[4 * i + 1], B[4 + j], s);
      s = std::fma(A[4 * i + 2], B[8 + j], s);
      s = std::fma(A[4 * i + 3], B[12 + j], s);
      C[4 * i + j] = s;
    }
}

// robot._axis_angle_transform: identity, then the rotation (or the prismatic offset).
inline void fkAxisAngle(const double* axis, double value, int type, double* T) {
  for (int k = 0; k < 16; ++k) T[k] = (k % 5 == 0) ? 1.0 : 0.0;
  if (type == FK_PRISMATIC) {
    T[3] = axis[0] * value; T[7] = axis[1] * value; T[11] = axis[2] * value;
    return;
  }
  const double x = axis[0], y = axis[1], z = axis[2];
  const double c = std::cos(value), s = std::sin(value);
  const double c1 = 1.0 - c;
  T[0] = c + x * x * c1;     T[1] = x * y * c1 - z * s; T[2] = x * z * c1 + y * s;
  T[4] = y * x * c1 + z * s; T[5] = c + y * y * c1;     T[6] = y * z * c1 - x * s;
  T[8] = z * x * c1 - y * s; T[9] = z * y * c1 + x * s; T[10] = c + z * z * c1;
}

// states: n x 6; out: n x 16 (row-major 4x4 per state). Returns false when the chain has no
// link_6 joint.
inline bool tcpPoses(const double* base, const FkJoint* joints, size_t joint_count, const double* world,
                     const double* tool, const double* states, size_t n, double* out) {
  bool has_link6 = false;
  for (size_t j = 0; j < joint_count; ++j) has_link6 = has_link6 || joints[j].link6;
  if (!has_link6) return false;
  double T[16], next[16], R[16], link6[16], wl[16];
  for (size_t i = 0; i < n; ++i) {
    const double* q = states + 6 * i;
    for (int k = 0; k < 16; ++k) T[k] = base[k];
    for (size_t j = 0; j < joint_count; ++j) {
      const FkJoint& J = joints[j];
      fkMatmul4(T, J.origin, next);
      for (int k = 0; k < 16; ++k) T[k] = next[k];
      if (J.q_index >= 0 && J.type != FK_FIXED) {
        fkAxisAngle(J.axis, q[J.q_index], J.type, R);
        fkMatmul4(T, R, next);
        for (int k = 0; k < 16; ++k) T[k] = next[k];
      }
      if (J.link6)
        for (int k = 0; k < 16; ++k) link6[k] = T[k];
    }
    fkMatmul4(world, link6, wl);
    fkMatmul4(wl, tool, out + 16 * i);
  }
  return true;
}

}  // namespace m710
