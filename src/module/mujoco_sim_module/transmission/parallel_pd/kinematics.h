// Closed-chain geometry for the A3 ankle and waist.
// Copyright 智元创新（上海）科技股份有限公司.
// Retained geometry; checked, bounded FK/Jacobian evaluation replaces hidden caches.
#pragma once
#include "pair_math.h"
namespace aimrt_mujoco_sim::mujoco_sim_module::parallel_pd {
using std::cos;
using std::pow;
using std::sin;
struct AnkleGeometry {
  int leg_index = 0;
  // 后缀为r是右侧参数， 后缀为l是左侧参数

  double xbr = -0.00250000277561226;  // 右连杆底球头相对上球头x坐标
  double ybr = 0.0122807328542056;    // 右连杆底球头相对上球头y坐标
  double zbr = -0.272712181093848;    // 右连杆底球头相对上球头z坐标

  double xbl = -0.0105000086955585;  // 左连杆底球头相对上球头x坐标
  double ybl = -0.0123424616655323;  // 左连杆底球头相对上球头y坐标
  double zbl = -0.194325530440064;   // 左连杆底球头相对上球头z坐标

  double hr = 0.2705;  // 连接右连杆的电机到十字轴z向高度，两者一个平面
  double hl = 0.1925;  // 连接左连杆的电机到十字轴z向高度，两者一个平面

  double xr = -0.037;     // 右连杆上球头，相对右连杆电机坐标原点X坐标
  double yr = -0.034531;  // 右连杆上球头，相对右连杆电机坐标原点Y坐标
  double zr = 0.0057122;  // 右连杆上球头，相对右连杆电机坐标原点Z坐标

  double xl = -0.0289999999999964;  // 左连杆上球头，相对左连杆电机坐标原点X坐标
  double yl = 0.0345924753159956;   // 左连杆上球头，相对左连杆电机坐标原点Y坐标
  double zl = 0.00532553511258108;  // 左连杆上球头，相对左连杆电机坐标原点Z坐标

  double ankle_j1_limit_high = 1.55;
  double ankle_j1_limit_low = -1.55;

  double ankle_j2_limit_high = 1.55;
  double ankle_j2_limit_low = -1.55;

  explicit AnkleGeometry(int leg_idx) {
    if (leg_idx == 0) {
      leg_index = 0;
    } else {
      // 右侧脚踝结构参数镜像处理
      leg_index = 1;

      xbl = -0.00250000277561226;  // 右连杆底球头相对上球头x坐标
      ybl = -0.0122807328542056;   // 右连杆底球头相对上球头y坐标
      zbl = -0.272712181093848;    // 右连杆底球头相对上球头z坐标

      xbr = -0.0105000086955585;  // 左连杆底球头相对上球头x坐标
      ybr = 0.0123424616655323;   // 左连杆底球头相对上球头y坐标
      zbr = -0.194325530440064;   // 左连杆底球头相对上球头z坐标

      hl = 0.2705;  // 连接右连杆的电机到十字轴z向高度，两者一个平面，原来0.195
      hr = 0.1925;  // 连接左连杆的电机到十字轴z向高度，两者一个平面

      xl = -0.037;     // 右连杆上球头，相对右连杆电机坐标原点X坐标
      yl = 0.034531;   // 右连杆上球头，相对右连杆电机坐标原点Y坐标
      zl = 0.0057122;  // 右连杆上球头，相对右连杆电机坐标原点Z坐标

      xr = -0.0289999999999964;  // 左连杆上球头，相对左连杆电机坐标原点X坐标
      yr = -0.0345924753159956;  // 左连杆上球头，相对左连杆电机坐标原点Y坐标
      zr = 0.00532553511258108;  // 左连杆上球头，相对左连杆电机坐标原点Z坐标
    }
  }

  // 计算脚踝方程组函数值
  Vec Residual(const Vec& mt, const Vec& pr) const {
    double tx = pr[1];
    double ty = pr[0];
    double j1 = mt[0];
    double j2 = mt[1];
    Vec f12 = {0, 0};

    f12[0] = -pow(xbl, 2) - pow(ybl, 2) - pow(zbl, 2) + pow(-xl + (xbl + xl) * cos(ty) + (ybl + yl) * sin(tx) * sin(ty) + (hl + zbl + zl) * sin(ty) * cos(tx), 2) + pow(yl * cos(j1) + zl * sin(j1) - (ybl + yl) * cos(tx) + (hl + zbl + zl) * sin(tx), 2) + pow(hl - yl * sin(j1) + zl * cos(j1) + (xbl + xl) * sin(ty) - (ybl + yl) * sin(tx) * cos(ty) - (hl + zbl + zl) * cos(tx) * cos(ty), 2);
    f12[1] = -pow(xbr, 2) - pow(ybr, 2) - pow(zbr, 2) + pow(-xr + (xbr + xr) * cos(ty) + (ybr + yr) * sin(tx) * sin(ty) + (hr + zbr + zr) * sin(ty) * cos(tx), 2) + pow(yr * cos(j2) + zr * sin(j2) - (ybr + yr) * cos(tx) + (hr + zbr + zr) * sin(tx), 2) + pow(hr - yr * sin(j2) + zr * cos(j2) + (xbr + xr) * sin(ty) - (ybr + yr) * sin(tx) * cos(ty) - (hr + zbr + zr) * cos(tx) * cos(ty), 2);
    return f12;
  }
};
struct WaistGeometry {
  // 下球头相对上球头坐标，表示在上球头坐标系
  double xb = 0.0052;
  double yb = 0.0034595;
  double zb = -0.096799;

  // waist pitch 到 关节轴线的Y向距离
  double yp = 0.059;
  // waist pitch 到 关节轴线的Z向距离
  double zp = 0.075;
  //  # waist pitch 和 waist roll的高度差，相对pitch
  double zpr = -0.005;

  // 底部十字轴到上球头X向距离
  double x1 = 0.0498;
  // 上球头相对关节轴线的Y坐标
  double y1 = -0.03996;
  // 上球头相对关节轴线的Z坐标
  double z1 = 0.0017987;

  double waist_j_limit_high = 1.6;
  double waist_j_limit_low = -1.6;

  // 计算腰部方程组函数值
  Vec Residual(const Vec& mt, const Vec& pr) const {
    double tx = pr[1];
    double ty = pr[0];
    double j1 = mt[0];
    double j2 = mt[1];
    Vec f12 = {0, 0};

    f12[0] = -pow(xb, 2) - pow(yb, 2) - pow(zb, 2) + pow(x1 - (x1 + xb) * cos(ty) + (zpr - (y1 + yb + yp) * sin(tx) + (z1 + zb + zp - zpr) * cos(tx)) * sin(ty), 2) + pow(y1 * sin(j1) + z1 * cos(j1) + zp - (x1 + xb) * sin(ty) - (zpr - (y1 + yb + yp) * sin(tx) + (z1 + zb + zp - zpr) * cos(tx)) * cos(ty), 2) + pow(-y1 * cos(j1) - yp + z1 * sin(j1) + (y1 + yb + yp) * cos(tx) + (z1 + zb + zp - zpr) * sin(tx), 2);
    f12[1] = -pow(xb, 2) - pow(yb, 2) - pow(zb, 2) + pow(x1 - (x1 + xb) * cos(ty) + (zpr + (y1 + yb + yp) * sin(tx) + (z1 + zb + zp - zpr) * cos(tx)) * sin(ty), 2) + pow(y1 * sin(j2) - z1 * cos(j2) - zp + (x1 + xb) * sin(ty) + (zpr + (y1 + yb + yp) * sin(tx) + (z1 + zb + zp - zpr) * cos(tx)) * cos(ty), 2) + pow(y1 * cos(j2) + yp + z1 * sin(j2) - (y1 + yb + yp) * cos(tx) + (z1 + zb + zp - zpr) * sin(tx), 2);
    return f12;
  }
};

struct KinematicsResult {
  Vec q{};
  Mat jacobian{};  // public motor order -> [pitch, roll]
  double residual = 0;
  int iterations = 0;
  bool valid = false;
};

class Kinematics {
 public:
  // 0 left ankle, 1 right ankle, 2 waist.
  explicit Kinematics(int kind) : kind_(kind), ankle_(kind == 0 ? 0 : 1) {}
  double MotorLimit() const { return kind_ == 2 ? 1.6 : 1.55; }
  void Reset() { seed_ = {}; }
  Vec Residual(Vec m, const Vec& q) const {
    if (kind_ == 0) std::swap(m[0], m[1]);
    return kind_ == 2 ? waist_.Residual(m, q) : ankle_.Residual(m, q);
  }
  KinematicsResult Evaluate(const Vec& m) {
    KinematicsResult out;
    const double limit = MotorLimit();
    if (!Finite(m) || std::abs(m[0]) > limit || std::abs(m[1]) > limit) return out;
    Vec q = seed_;
    for (int iteration = 0; iteration < 16; ++iteration) {
      const Vec f = Residual(m, q);
      const Mat fq = Derivative(m, q, false);
      out.iterations = iteration + 1;
      out.residual = Norm(f);
      if (!Finite(f) || !Finite(fq)) return out;
      if (out.residual < 1e-10) {
        const Mat fm = Derivative(m, q, true);
        Vec c0{}, c1{};
        if (!Solve(fq, {-fm[0][0], -fm[1][0]}, c0) ||
            !Solve(fq, {-fm[0][1], -fm[1][1]}, c1)) return out;
        out.jacobian = {{{c0[0], c1[0]}, {c0[1], c1[1]}}};
        Vec check{};
        if (!Solve(out.jacobian, {1, 0}, check)) return out;
        out.q = q;
        out.valid = true;
        seed_ = q;
        return out;
      }
      Vec delta{};
      if (!Solve(fq, {-f[0], -f[1]}, delta)) return out;
      // Bounded line search keeps the warm-start branch continuous.
      double scale = std::min(1.0, 0.25 / std::max(Norm(delta), 1e-30));
      bool accepted = false;
      for (int trial = 0; trial < 8; ++trial, scale *= 0.5) {
        Vec next = {q[0] + scale * delta[0], q[1] + scale * delta[1]};
        if (std::abs(next[0]) <= 1.5 && std::abs(next[1]) <= 1.5 &&
            Norm(Residual(m, next)) < out.residual) {
          q = next;
          accepted = true;
          break;
        }
      }
      if (!accepted) return out;
    }
    return out;  // No stale Jacobian on failure.
  }

 private:
  Mat Derivative(const Vec& m, const Vec& q, bool motor) const {
    Mat result{};
    constexpr double h = 1e-6;
    for (int j = 0; j < 2; ++j) {
      Vec plus = motor ? m : q, minus = plus;
      plus[j] += h;
      minus[j] -= h;
      Vec fp = motor ? Residual(plus, q) : Residual(m, plus);
      Vec fn = motor ? Residual(minus, q) : Residual(m, minus);
      for (int i = 0; i < 2; ++i) result[i][j] = (fp[i] - fn[i]) / (2 * h);
    }
    return result;
  }
  int kind_;
  AnkleGeometry ankle_;
  WaistGeometry waist_;
  Vec seed_{};
};
}  // namespace aimrt_mujoco_sim::mujoco_sim_module::parallel_pd
