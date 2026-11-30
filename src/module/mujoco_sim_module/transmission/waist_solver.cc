/*
 * @版权所有: 智元创新（上海）科技股份有限公司
 * @日期：2025年11月21日
 * @功能：将腰部pitch和roll与与两个关节位置速度力矩进行互相转换，同时增加了适配强化学习专属的转换
 */

#include "a3_ankle_waist_solver/waist_solver.h"

using namespace zy;

struct WaistAnalyticalSolver::Impl {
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

  mat22d jacobi{{{0.4, 0.7},
                 {0.4, -0.7}}};

  // 计算腰部方程组函数值
  vec2d compute_eqs(const waist_j1j2 &mt, const waist_pr &pr) {
    double tx = pr[1];
    double ty = pr[0];
    double j1 = mt[0];
    double j2 = mt[1];
    vec2d f12 = {0, 0};

    f12[0] = -pow(xb, 2) - pow(yb, 2) - pow(zb, 2) + pow(x1 - (x1 + xb) * cos(ty) + (zpr - (y1 + yb + yp) * sin(tx) + (z1 + zb + zp - zpr) * cos(tx)) * sin(ty), 2) + pow(y1 * sin(j1) + z1 * cos(j1) + zp - (x1 + xb) * sin(ty) - (zpr - (y1 + yb + yp) * sin(tx) + (z1 + zb + zp - zpr) * cos(tx)) * cos(ty), 2) + pow(-y1 * cos(j1) - yp + z1 * sin(j1) + (y1 + yb + yp) * cos(tx) + (z1 + zb + zp - zpr) * sin(tx), 2);
    f12[1] = -pow(xb, 2) - pow(yb, 2) - pow(zb, 2) + pow(x1 - (x1 + xb) * cos(ty) + (zpr + (y1 + yb + yp) * sin(tx) + (z1 + zb + zp - zpr) * cos(tx)) * sin(ty), 2) + pow(y1 * sin(j2) - z1 * cos(j2) - zp + (x1 + xb) * sin(ty) + (zpr + (y1 + yb + yp) * sin(tx) + (z1 + zb + zp - zpr) * cos(tx)) * cos(ty), 2) + pow(y1 * cos(j2) + yp + z1 * sin(j2) - (y1 + yb + yp) * cos(tx) + (z1 + zb + zp - zpr) * sin(tx), 2);
    return f12;
  }

  // 计算腰部方程组雅可比
  mat22d compute_eqs_jacobi(const waist_j1j2 &mt, const waist_pr &pr) {
    double tx = pr[1];
    double ty = pr[0];
    mat22d J{{{0.0, 0.0},
              {0.0, -0.0}}};
    const double h = 1e-6;  // 步长
    vec2d tx_plus_h, tx_minus_h;
    vec2d ty_plus_h, ty_minus_h;
    tx_plus_h = {ty, tx + h};
    tx_minus_h = {ty, tx - h};

    ty_plus_h = {ty + h, tx};
    ty_minus_h = {ty - h, tx};

    // 使用中心差分法计算偏导数
    auto f12_plus_tx = compute_eqs(mt, tx_plus_h);
    auto f12_minus_tx = compute_eqs(mt, tx_minus_h);
    auto f12_plus_ty = compute_eqs(mt, ty_plus_h);
    auto f12_minus_ty = compute_eqs(mt, ty_minus_h);

    // df1/dtx
    J[0][0] = (f12_plus_tx[0] - f12_minus_tx[0]) / (2 * h);
    // df2/dtx
    J[1][0] = (f12_plus_tx[1] - f12_minus_tx[1]) / (2 * h);
    // df1/dty
    J[0][1] = (f12_plus_ty[0] - f12_minus_ty[0]) / (2 * h);
    // df2/dty
    J[1][1] = (f12_plus_ty[1] - f12_minus_ty[1]) / (2 * h);
    return J;
  }

  // 计算FK, 同时计算出雅可比矩阵
  bool newton_solve_fk(const waist_j1j2 &mt, waist_pr &pr, int max_iter = 50, double tol = 1e-6) {
    vec2d F;      // 函数值向量
    vec2d delta;  // 解的变化量

    for (int iter = 0; iter < max_iter; ++iter) {
      F = compute_eqs(mt, pr);
      F[0] *= -1;
      F[1] *= -1;

      // 检查收敛性, 顺便更新下矩阵雅可比
      if (std::abs(F[0]) < tol && std::abs(F[1]) < tol) {
        update_waist_jacobi(mt, pr);
        return true;
      }

      auto J = compute_eqs_jacobi(mt, pr);

      // 解线性方程组 J * delta = F
      // 直接使用克莱姆法则求解2x2系统
      double det = J[0][0] * J[1][1] - J[0][1] * J[1][0];
      if (std::abs(det) < 1e-12) {
        // 取消日志打印by henning
        // std::cerr << "[waist](newton_solve_fk) Jacobian is singular, det = " << det << std::endl;
        return false;
      }

      delta[0] = (F[0] * J[1][1] - F[1] * J[0][1]) / det;
      delta[1] = (J[0][0] * F[1] - J[1][0] * F[0]) / det;

      // 更新解
      pr[1] += delta[0];
      pr[0] += delta[1];

      // 防止角度超出合理范围
      pr[1] = fmod(pr[1], 2 * M_PI);
      pr[0] = fmod(pr[0], 2 * M_PI);
    }

    // std::cout << "[waist](newton_solve_fk) Newton's method did not converge after " << max_iter << " iterations"
    //         << "          " << mt.transpose() << std::endl;
    return false;
  }

  void update_waist_jacobi(const waist_j1j2 &mt, const waist_pr &pr) {
    // 计算雅可比矩阵 J = ∂F/∂(tx,ty)
    auto J = compute_eqs_jacobi(mt, pr);

    // 计算 ∂F/∂j1 和 ∂F/∂j2
    const double h = 1e-6;
    vec2d j1_plus_h = {mt[0] + h, mt[1]};
    vec2d j1_minus_h = {mt[0] - h, mt[1]};
    vec2d j2_plus_h = {mt[0], mt[1] + h};
    vec2d j2_minus_h = {mt[0], mt[1] - h};

    auto f12_j1p = compute_eqs(j1_plus_h, pr);
    auto f12_j1m = compute_eqs(j1_minus_h, pr);
    auto f12_j2p = compute_eqs(j2_plus_h, pr);
    auto f12_j2m = compute_eqs(j2_minus_h, pr);

    vec2d dF_dj1 = {-(f12_j1p[0] - f12_j1m[0]) / (2 * h), -(f12_j1p[1] - f12_j1m[1]) / (2 * h)};

    vec2d dF_dj2 = {-(f12_j2p[0] - f12_j2m[0]) / (2 * h), -(f12_j2p[1] - f12_j2m[1]) / (2 * h)};

    // 解线性方程组 J * [dtx/dj1; dty/dj1] = dF/dj1
    double det = J[0][0] * J[1][1] - J[0][1] * J[1][0];
    if (fabs(det) < 1e-12) {
      // 此次更新失败直接使用之前的值，不要去抛异常了
      return;
      // throw std::runtime_error("Jacobian is singular, cannot compute derivatives");
    }

    // 对j1的导数
    jacobi[1][0] = (dF_dj1[0] * J[1][1] - dF_dj1[1] * J[0][1]) / det;
    jacobi[0][0] = (J[0][0] * dF_dj1[1] - J[1][0] * dF_dj1[0]) / det;

    // 对j2的导数
    jacobi[1][1] = (dF_dj2[0] * J[1][1] - dF_dj2[1] * J[0][1]) / det;
    jacobi[0][1] = (J[0][0] * dF_dj2[1] - J[1][0] * dF_dj2[0]) / det;
  }
};

WaistAnalyticalSolver::WaistAnalyticalSolver() {
  impl_ = new Impl();
}

WaistAnalyticalSolver::~WaistAnalyticalSolver() {
  delete impl_;
}

namespace SafeMath {
constexpr double EPSILON = 1e-10;

double safe_asin(double x) {
  if (x > 1.0) {
    x = fmod(x, 1.0);
  }
  if (x < -1.0) {
    x = fmod(x, -1.0);
  }
  return std::asin(x);
}

double safe_sqrt(double x) {
  if (x < 0.0) {
    return 0.0;  // 接近0的负数返回0
  }
  return std::sqrt(x);
}

bool is_valid_number(double x) {
  return !std::isnan(x) && !std::isinf(x);
}
}  // namespace SafeMath

using namespace SafeMath;

waist_j1j2 WaistAnalyticalSolver::IK(const waist_pr &pr) const {
  waist_j1j2 j12 = {0, 0};
  double ty = pr[0];
  double tx = pr[1];

  // 第一部分计算
  double C1 = -impl_->xb * impl_->xb - impl_->yb * impl_->yb - impl_->zb * impl_->zb +
              std::pow(impl_->x1 - (impl_->x1 + impl_->xb) * std::cos(ty) +
                           (impl_->zpr - (impl_->y1 + impl_->yb + impl_->yp) * std::sin(tx) +
                            (impl_->z1 + impl_->zb + impl_->zp - impl_->zpr) * std::cos(tx)) *
                               std::sin(ty),
                       2);

  double D1 = impl_->zp - (impl_->x1 + impl_->xb) * std::sin(ty) -
              (impl_->zpr - (impl_->y1 + impl_->yb + impl_->yp) * std::sin(tx) +
               (impl_->z1 + impl_->zb + impl_->zp - impl_->zpr) * std::cos(tx)) *
                  std::cos(ty);

  double E1 = (impl_->y1 + impl_->yb + impl_->yp) * std::cos(tx) +
              (impl_->z1 + impl_->zb + impl_->zp - impl_->zpr) * std::sin(tx) - impl_->yp;

  double CC1 = -C1 - impl_->y1 * impl_->y1 - D1 * D1 - E1 * E1 - impl_->z1 * impl_->z1;
  double BB1 = 2 * D1 * impl_->y1 + 2 * E1 * impl_->z1;
  double AA1 = 2 * D1 * impl_->z1 - 2 * E1 * impl_->y1;

  // if (!is_valid_number(AA1) || !is_valid_number(BB1)) {
  //     throw std::runtime_error("Invalid intermediate values in first calculation");
  // }

  double temp1 = safe_sqrt(AA1 * AA1 + BB1 * BB1);

  // 避免除零和数值溢出
  if (std::abs(temp1) < EPSILON) {
    temp1 = std::copysign(EPSILON, temp1);
    // throw std::runtime_error("Division by zero in second calculation");
  }
  double ratio1 = AA1 / temp1;
  double ratio2 = CC1 / temp1;

  double j1 = safe_asin(ratio1) - safe_asin(ratio2);

  // 第二部分计算
  double C2 = -impl_->xb * impl_->xb - impl_->yb * impl_->yb - impl_->zb * impl_->zb +
              std::pow(impl_->x1 - (impl_->x1 + impl_->xb) * std::cos(ty) +
                           (impl_->zpr + (impl_->y1 + impl_->yb + impl_->yp) * std::sin(tx) +
                            (impl_->z1 + impl_->zb + impl_->zp - impl_->zpr) * std::cos(tx)) *
                               std::sin(ty),
                       2);

  double D2 = -impl_->zp + (impl_->x1 + impl_->xb) * std::sin(ty) +
              (impl_->zpr + (impl_->y1 + impl_->yb + impl_->yp) * std::sin(tx) +
               (impl_->z1 + impl_->zb + impl_->zp - impl_->zpr) * std::cos(tx)) *
                  std::cos(ty);

  double E2 = impl_->yp - (impl_->y1 + impl_->yb + impl_->yp) * std::cos(tx) +
              (impl_->z1 + impl_->zb + impl_->zp - impl_->zpr) * std::sin(tx);

  double CC2 = -C2 - impl_->y1 * impl_->y1 - D2 * D2 - E2 * E2 - impl_->z1 * impl_->z1;
  double BB2 = 2 * D2 * impl_->y1 + 2 * E2 * impl_->z1;
  double AA2 = 2 * E2 * impl_->y1 - 2 * D2 * impl_->z1;

  // if (!is_valid_number(AA2) || !is_valid_number(BB2)) {
  //     throw std::runtime_error("Invalid intermediate values in second calculation");
  // }

  double temp2 = safe_sqrt(AA2 * AA2 + BB2 * BB2);

  // 避免除零和数值溢出
  if (std::abs(temp2) < EPSILON) {
    temp2 = std::copysign(EPSILON, temp2);
    // throw std::runtime_error("Division by zero in second calculation");
  }

  double ratio3 = CC2 / temp2;
  double ratio4 = AA2 / temp2;

  double j2 = safe_asin(ratio3) - safe_asin(ratio4);
  j12[0] = j1;
  j12[1] = j2;

  return j12;
}

waist_pr WaistAnalyticalSolver::FK(const waist_j1j2 &mp) const {
  waist_j1j2 j12 = mp;
  if (!std::isfinite(j12[0])) {
    // std::cerr << "Warning: DIK() result[0] is not finite, using default value." << std::endl;
    j12[0] = 0;
  }
  if (!std::isfinite(j12[1])) {
    // std::cerr << "Warning: DIK() result[1] is not finite, using default value." << std::endl;
    j12[1] = 0;
  }
  // todo modify here
  if (j12[0] < impl_->waist_j_limit_low) {
    j12[0] = impl_->waist_j_limit_low;
  }
  if (j12[0] > impl_->waist_j_limit_high) {
    j12[0] = impl_->waist_j_limit_high;
  }
  if (j12[1] < -impl_->waist_j_limit_high) {
    j12[1] = -impl_->waist_j_limit_high;
  }
  if (j12[1] > -impl_->waist_j_limit_low) {
    j12[1] = -impl_->waist_j_limit_low;
  }

  waist_pr pr{0, 0};
  impl_->newton_solve_fk(j12, pr);
  // std::cout << "Newton solve fk failed : " << j12.transpose() << std::endl;
  return pr;
}

waist_j1j2 WaistAnalyticalSolver::DIK(const waist_pr &vel_pr) const {
  auto result = mat22dProduct(mat22dInverse(impl_->jacobi), vel_pr);
  if (!std::isfinite(result[0])) {
    // std::cerr << "Warning: DIK() result[0] is not finite, using default value." << std::endl;
    result[0] = 0;
  }
  if (!std::isfinite(result[1])) {
    // std::cerr << "Warning: DIK() result[1] is not finite, using default value." << std::endl;
    result[1] = 0;
  }
  return result;
}

waist_pr WaistAnalyticalSolver::DFK(const waist_j1j2 &vel_m) const {
  return mat22dProduct(impl_->jacobi, vel_m);
}

waist_j1j2 WaistAnalyticalSolver::IDyn(const waist_pr &tau_pr) const {
  auto result = mat22dProduct(mat22dTranspose(impl_->jacobi), tau_pr);
  if (!std::isfinite(result[0])) {
    // std::cerr << "Warning: IDyn() result[0] is not finite, using default value." << std::endl;
    result[0] = 0;
  }
  if (!std::isfinite(result[1])) {
    // std::cerr << "Warning: IDyn() result[1] is not finite, using default value." << std::endl;
    result[1] = 0;
  }
  return result;
}

waist_pr WaistAnalyticalSolver::FDyn(const waist_j1j2 &tau_m) const {
  return mat22dProduct(mat22dInverse(mat22dTranspose(impl_->jacobi)), tau_m);
}

waist_j1j2 WaistAnalyticalSolver::RlConvertKd(const waist_pr &kd) {
  if (kd[0] < 0 || kd[1] < 0 || kd[0] > 30 || kd[1] > 30) {
    // std::cerr << "Error in RlConvertKd() kd should be in range (0, 20], using default kd 2 2" << std::endl;
    return {2, 2};
  }

  mat22d Kd;
  Kd[0][1] = 0;
  Kd[1][0] = 0;
  Kd[0][0] = kd[0];
  Kd[1][1] = kd[1];

  mat22d temp_result = mat22dMulmat22d(mat22dMulmat22d(mat22dTranspose(impl_->jacobi), Kd), impl_->jacobi);
  waist_j1j2 result;
  result[0] = std::abs(temp_result[0][0]);
  result[1] = std::abs(temp_result[1][1]);
  if (!std::isfinite(result[0])) {
    // std::cerr << "Warning: RlConvertKd() result[0] is not finite, using default value." << std::endl;
    result[0] = 0;
  }
  if (!std::isfinite(result[1])) {
    // std::cerr << "Warning: RlConvertKd() result[1] is not finite, using default value." << std::endl;
    result[1] = 0;
  }
  return result;
}

waist_j1j2 WaistAnalyticalSolver::RlConvertPos(const waist_pr &kp, const waist_pr &pr_err) {
  if (kp[0] <= 0 || kp[1] <= 0 || kp[0] > 1500 || kp[1] > 1500) {
    // std::cerr << "Error in RlConvertPos() kp should be in range (0, 500]" << std::endl;
    return {0, 0};
  }

  if (std::abs(pr_err[0]) > 15.0 || std::abs(pr_err[1]) > 15.0) {
    // std::cerr << "Error in RlConvertPos() pr_err should be in range (-15, 15), now we get : " << pr_err << std::endl;
    return {0, 0};
  }

  mat22d Kp;
  Kp[0][1] = 0;
  Kp[1][0] = 0;
  Kp[0][0] = kp[0];
  Kp[1][1] = kp[1];
  waist_j1j2 result = mat22dProduct(mat22dMulmat22d(mat22dMulmat22d(mat22dInverse(Kp), mat22dTranspose(impl_->jacobi)), Kp), pr_err);
  if (!std::isfinite(result[0])) {
    // std::cerr << "Warning: RlConvertPos() result[0] is not finite, using default value." << std::endl;
    result[0] = 0;
  }
  if (!std::isfinite(result[1])) {
    // std::cerr << "Warning: RlConvertPos() result[1] is not finite, using default value." << std::endl;
    result[1] = 0;
  }
  return result;
}