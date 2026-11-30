#pragma once
#include <algorithm>
#include <array>
#include <cmath>

namespace aimrt_mujoco_sim::mujoco_sim_module::parallel_pd {
using Vec = std::array<double, 2>;
using Mat = std::array<Vec, 2>;
inline bool Finite(const Vec& v) { return std::isfinite(v[0]) && std::isfinite(v[1]); }
inline bool Finite(const Mat& m) { return Finite(m[0]) && Finite(m[1]); }
inline double Norm(const Vec& v) { return std::max(std::abs(v[0]), std::abs(v[1])); }
inline Vec Mul(const Mat& a, const Vec& v) {
  return {a[0][0] * v[0] + a[0][1] * v[1], a[1][0] * v[0] + a[1][1] * v[1]};
}
inline Vec TransposeMul(const Mat& a, const Vec& v) {
  return {a[0][0] * v[0] + a[1][0] * v[1], a[0][1] * v[0] + a[1][1] * v[1]};
}
inline bool Solve(const Mat& a, const Vec& b, Vec& x) {
  if (!Finite(a) || !Finite(b)) return false;
  const double det = a[0][0] * a[1][1] - a[0][1] * a[1][0];
  const double size = std::max(Norm(a[0]), Norm(a[1]));
  // Reject ill-conditioned systems; never fabricate an inverse by clamping det.
  if (size < 1e-12 || std::abs(det) < 1e-6 * size * size) return false;
  x = {(b[0] * a[1][1] - a[0][1] * b[1]) / det,
       (a[0][0] * b[1] - b[0] * a[1][0]) / det};
  return Finite(x);
}
inline Vec CongruenceDiagonal(const Mat& a, const Vec& gain) {
  return {gain[0] * a[0][0] * a[0][0] + gain[1] * a[1][0] * a[1][0],
          gain[0] * a[0][1] * a[0][1] + gain[1] * a[1][1] * a[1][1]};
}
}  // namespace aimrt_mujoco_sim::mujoco_sim_module::parallel_pd
