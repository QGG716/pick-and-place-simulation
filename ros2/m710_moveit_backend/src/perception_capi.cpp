// C ABI of the box recovery kernels (round 4 task 2.2): loaded through ctypes by
// workbench/single_carton/perception_native.py (the interpreter lock is released during a call).
// No ROS, MoveIt or device dependency: the box recovery children load it.
#include "perception_ransac.h"
#include "perception_witness.h"

extern "C" {

// Interface version (additive: a version only adds functions; a changed signature gets a new name).
// Callers refuse a lower version. 1: eco65_ransac_best_plane, 2: eco65_plane_free_witnesses.
int eco65_perception_abi_version() { return 2; }

int64_t eco65_ransac_best_plane(const double* fit, int64_t n, const int64_t* triplets, int64_t k, double residual,
                                uint8_t* out_mask, int64_t* out_count) {
  return eco65_perception::ransac_best_plane(fit, n, triplets, k, residual, out_mask, out_count);
}

// queries: nq x {axis, other, sign} int32 and nq x {strip_lo, strip_hi, edge} double; results: nq x {count, found, y, x}
// int64 and nq x {value, z, local0, local1, local2} double.
void eco65_plane_free_witnesses(const double* p, int64_t H, int64_t W, const double* normal, double s, double margin,
                                int32_t guard, const double* t, const double* R, const int32_t* qi, const double* qd,
                                int32_t nq, int64_t* ri, double* rd) {
  std::vector<eco65_perception::WitnessQuery> queries(nq);
  std::vector<eco65_perception::WitnessResult> results(nq);
  for (int32_t k = 0; k < nq; ++k)
    queries[k] = {qi[3 * k], qi[3 * k + 1], qi[3 * k + 2], qd[3 * k], qd[3 * k + 1], qd[3 * k + 2]};
  eco65_perception::plane_free_witnesses(p, H, W, normal, s, margin, guard, t, R, queries.data(), nq, results.data());
  for (int32_t k = 0; k < nq; ++k) {
    const auto& r = results[k];
    ri[4 * k] = r.count; ri[4 * k + 1] = r.found; ri[4 * k + 2] = r.y; ri[4 * k + 3] = r.x;
    rd[5 * k] = r.value; rd[5 * k + 1] = r.z; rd[5 * k + 2] = r.local0; rd[5 * k + 3] = r.local1; rd[5 * k + 4] = r.local2;
  }
}

}
