/*
 * @版权所有: 智元创新（上海）科技股份有限公司
 * @日期：2025年11月21日
 * @功能：将脚踝pitch和roll与单腿J5J6位置速度力矩进行互相转换，同时增加了适配强化学习专属的转换
 */

#include "a3_ankle_waist_solver/ankle_solver.h"

using namespace zy;

struct AnkleAnalyticalSolver::Impl {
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

  mat22d jacobi{{{0.4, 0.7},
                 {0.4, -0.7}}};

  explicit Impl(int leg_idx) {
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
  vec2d compute_eqs(const ankle_j5j6 &mt, const ankle_pr &pr) {
    double tx = pr[1];
    double ty = pr[0];
    double j1 = mt[0];
    double j2 = mt[1];
    vec2d f12 = {0, 0};

    f12[0] = -pow(xbl, 2) - pow(ybl, 2) - pow(zbl, 2) + pow(-xl + (xbl + xl) * cos(ty) + (ybl + yl) * sin(tx) * sin(ty) + (hl + zbl + zl) * sin(ty) * cos(tx), 2) + pow(yl * cos(j1) + zl * sin(j1) - (ybl + yl) * cos(tx) + (hl + zbl + zl) * sin(tx), 2) + pow(hl - yl * sin(j1) + zl * cos(j1) + (xbl + xl) * sin(ty) - (ybl + yl) * sin(tx) * cos(ty) - (hl + zbl + zl) * cos(tx) * cos(ty), 2);
    f12[1] = -pow(xbr, 2) - pow(ybr, 2) - pow(zbr, 2) + pow(-xr + (xbr + xr) * cos(ty) + (ybr + yr) * sin(tx) * sin(ty) + (hr + zbr + zr) * sin(ty) * cos(tx), 2) + pow(yr * cos(j2) + zr * sin(j2) - (ybr + yr) * cos(tx) + (hr + zbr + zr) * sin(tx), 2) + pow(hr - yr * sin(j2) + zr * cos(j2) + (xbr + xr) * sin(ty) - (ybr + yr) * sin(tx) * cos(ty) - (hr + zbr + zr) * cos(tx) * cos(ty), 2);
    return f12;
  }

  // 计算脚踝方程组雅可比
  mat22d compute_eqs_jacobi(const ankle_j5j6 &mt, const ankle_pr &pr) {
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
  bool newton_solve_fk(const ankle_j5j6 &mt, ankle_pr &pr, int max_iter = 50, double tol = 1e-6) {
    vec2d F;      // 函数值向量
    vec2d delta;  // 解的变化量

    for (int iter = 0; iter < max_iter; ++iter) {
      F = compute_eqs(mt, pr);
      F[0] *= -1;
      F[1] *= -1;

      // 检查收敛性, 顺便更新下矩阵雅可比
      if (std::abs(F[0]) < tol && std::abs(F[1]) < tol) {
        update_ankle_jacobi(mt, pr);
        return true;
      }

      auto J = compute_eqs_jacobi(mt, pr);

      // 解线性方程组 J * delta = F
      // 直接使用克莱姆法则求解2x2系统
      double det = J[0][0] * J[1][1] - J[0][1] * J[1][0];
      if (std::abs(det) < 1e-12) {
        // 取消日志打印by henning
        // std::cerr << "[ankle](newton_solve_fk) Jacobian is singular, det = " << det << std::endl;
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

    // std::cout << "[ankle](newton_solve_fk) Newton's method did not converge after " << max_iter << " iterations"
    //         << "          " << mt.transpose() << std::endl;
    return false;
  }

  void update_ankle_jacobi(const ankle_j5j6 &mt, const ankle_pr &pr) {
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

AnkleAnalyticalSolver::AnkleAnalyticalSolver(int leg_index) {
  impl_ = new Impl(leg_index);
}

AnkleAnalyticalSolver::~AnkleAnalyticalSolver() {
  delete impl_;
}

ankle_j5j6 AnkleAnalyticalSolver::IK(const ankle_pr &pr) const {
  ankle_j5j6 j12{0, 0};

  double ty = pr[0];
  double tx = pr[1];
  // 左侧计算
  double C1 = -impl_->xbl * impl_->xbl - impl_->ybl * impl_->ybl - impl_->zbl * impl_->zbl +
              (-impl_->xl + (impl_->xbl + impl_->xl) * cos(ty) + (impl_->ybl + impl_->yl) * sin(tx) * sin(ty) +
               (impl_->hl + impl_->zbl + impl_->zl) * sin(ty) * cos(tx)) *
                  (-impl_->xl + (impl_->xbl + impl_->xl) * cos(ty) + (impl_->ybl + impl_->yl) * sin(tx) * sin(ty) +
                   (impl_->hl + impl_->zbl + impl_->zl) * sin(ty) * cos(tx));

  double D1 = -(impl_->ybl + impl_->yl) * cos(tx) + (impl_->hl + impl_->zbl + impl_->zl) * sin(tx);
  double E1 = (impl_->xbl + impl_->xl) * sin(ty) - (impl_->ybl + impl_->yl) * sin(tx) * cos(ty) -
              (impl_->hl + impl_->zbl + impl_->zl) * cos(tx) * cos(ty) + impl_->hl;

  double CC1 = -C1 - E1 * E1 - D1 * D1 - impl_->zl * impl_->zl - impl_->yl * impl_->yl;
  double AA1 = 2 * impl_->zl * E1 + 2 * D1 * impl_->yl;
  double BB1 = 2 * impl_->zl * D1 - 2 * E1 * impl_->yl;

  double denominator1 = sqrt(AA1 * AA1 + BB1 * BB1);

  // 防NaN处理：检查分母和asin参数范围
  double j1 = 0.0;
  if (denominator1 < std::numeric_limits<double>::epsilon()) {
    // 取消cout日志打印
    // std::cout << "Warning: denominator1 is too small, using default j1 value." << std::endl;
  } else {
    double asin_arg1 = CC1 / denominator1;
    double asin_arg2 = AA1 / denominator1;

    // 确保asin参数在[-1, 1]范围内
    asin_arg1 = std::max(-1.0, std::min(1.0, asin_arg1));
    asin_arg2 = std::max(-1.0, std::min(1.0, asin_arg2));

    j1 = -asin(asin_arg1) + asin(asin_arg2);

    // 检查结果是否为NaN
    if (std::isnan(j1)) {
      // 取消cout日志打印
      // std::cout << "Warning: j1 is NaN, using default value." << std::endl;
      j1 = 0.0;
    }
  }

  // 右侧计算
  double C2 = -impl_->xbr * impl_->xbr - impl_->ybr * impl_->ybr - impl_->zbr * impl_->zbr +
              (-impl_->xr + (impl_->xbr + impl_->xr) * cos(ty) + (impl_->ybr + impl_->yr) * sin(tx) * sin(ty) +
               (impl_->hr + impl_->zbr + impl_->zr) * sin(ty) * cos(tx)) *
                  (-impl_->xr + (impl_->xbr + impl_->xr) * cos(ty) + (impl_->ybr + impl_->yr) * sin(tx) * sin(ty) +
                   (impl_->hr + impl_->zbr + impl_->zr) * sin(ty) * cos(tx));

  double D2 = -(impl_->ybr + impl_->yr) * cos(tx) + (impl_->hr + impl_->zbr + impl_->zr) * sin(tx);
  double E2 = (impl_->xbr + impl_->xr) * sin(ty) - (impl_->ybr + impl_->yr) * sin(tx) * cos(ty) -
              (impl_->hr + impl_->zbr + impl_->zr) * cos(tx) * cos(ty) + impl_->hr;

  double CC2 = -C2 - E2 * E2 - D2 * D2 - impl_->zr * impl_->zr - impl_->yr * impl_->yr;
  double AA2 = 2 * impl_->zr * E2 + 2 * D2 * impl_->yr;
  double BB2 = 2 * impl_->zr * D2 - 2 * E2 * impl_->yr;

  double denominator2 = sqrt(AA2 * AA2 + BB2 * BB2);

  // 防NaN处理：检查分母和asin参数范围
  double j2 = 0.0;
  if (denominator2 < std::numeric_limits<double>::epsilon()) {
    // std::cout << "Warning: denominator2 is too small, using default j2 value." << std::endl;
  } else {
    double asin_arg3 = CC2 / denominator2;
    double asin_arg4 = AA2 / denominator2;

    // 确保asin参数在[-1, 1]范围内
    asin_arg3 = std::max(-1.0, std::min(1.0, asin_arg3));
    asin_arg4 = std::max(-1.0, std::min(1.0, asin_arg4));

    j2 = asin(asin_arg3) - asin(asin_arg4);

    // 检查结果是否为NaN
    if (std::isnan(j2)) {
      // std::cout << "Warning: j2 is NaN, using default value." << std::endl;
      j2 = 0.0;
    }
  }

  j12[0] = j1;
  j12[1] = j2;
  if (impl_->leg_index == 0) {
    j12[0] = j2;
    j12[1] = j1;
  }
  return j12;
}

ankle_pr AnkleAnalyticalSolver::FK(const ankle_j5j6 &mp) const {
  ankle_j5j6 j12 = mp;
  if (!std::isfinite(j12[0])) {
    // std::cerr << "Warning: DIK() result[0] is not finite, using default value." << std::endl;
    j12[0] = 0;
  }
  if (!std::isfinite(j12[1])) {
    // std::cerr << "Warning: DIK() result[1] is not finite, using default value." << std::endl;
    j12[1] = 0;
  }
  if (impl_->leg_index == 0) {
    j12[0] = mp[1];
    j12[1] = mp[0];
  }

  // todo modify here
  if (j12[0] < impl_->ankle_j1_limit_low) {
    j12[0] = impl_->ankle_j1_limit_low;
  }
  if (j12[0] > impl_->ankle_j1_limit_high) {
    j12[0] = impl_->ankle_j1_limit_high;
  }
  if (j12[1] < impl_->ankle_j2_limit_low) {
    j12[1] = impl_->ankle_j2_limit_low;
  }
  if (j12[1] > impl_->ankle_j2_limit_high) {
    j12[1] = impl_->ankle_j2_limit_high;
  }

  ankle_pr pr{0, 0};
  impl_->newton_solve_fk(j12, pr);
  // std::cout << "Newton solve fk failed : " << j12.transpose() << std::endl;
  return pr;
}

ankle_j5j6 AnkleAnalyticalSolver::DIK(const ankle_pr &vel_pr) const {
  auto result = mat22dProduct(mat22dInverse(impl_->jacobi), vel_pr);
  if (impl_->leg_index == 0) {
    double temp = result[0];
    result[0] = result[1];
    result[1] = temp;
  }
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

ankle_pr AnkleAnalyticalSolver::DFK(const ankle_j5j6 &vel_m) const {
  ankle_j5j6 j5j6_vel = vel_m;
  if (impl_->leg_index == 0) {
    j5j6_vel[0] = vel_m[1];
    j5j6_vel[1] = vel_m[0];
  }
  return mat22dProduct(impl_->jacobi, j5j6_vel);
}

ankle_j5j6 AnkleAnalyticalSolver::IDyn(const ankle_pr &tau_pr) const {
  auto result = mat22dProduct(mat22dTranspose(impl_->jacobi), tau_pr);
  if (impl_->leg_index == 0) {
    double temp = result[0];
    result[0] = result[1];
    result[1] = temp;
  }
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

ankle_pr AnkleAnalyticalSolver::FDyn(const ankle_j5j6 &tau_m) const {
  ankle_j5j6 j5j6_tau = tau_m;
  if (impl_->leg_index == 0) {
    j5j6_tau[0] = tau_m[1];
    j5j6_tau[1] = tau_m[0];
  }
  return mat22dProduct(mat22dInverse(mat22dTranspose(impl_->jacobi)), j5j6_tau);
}

ankle_j5j6 AnkleAnalyticalSolver::RlConvertKd(const ankle_pr &kd) {
  if (kd[0] < 0 || kd[1] < 0 || kd[0] > 30 || kd[1] > 30) {
    // std::cerr << "Error in RlConvertKd() kd should be in range (0, 30], using default kd 2 2" << std::endl;
    return {2, 2};
  }

  mat22d Kd;
  Kd[0][1] = 0;
  Kd[1][0] = 0;
  Kd[0][0] = kd[0];
  Kd[1][1] = kd[1];

  mat22d temp_result = mat22dMulmat22d(mat22dMulmat22d(mat22dTranspose(impl_->jacobi), Kd), impl_->jacobi);
  ankle_j5j6 result;
  result[0] = std::abs(temp_result[0][0]);
  result[1] = std::abs(temp_result[1][1]);
  if (impl_->leg_index == 0) {
    double temp = result[0];
    result[0] = result[1];
    result[1] = temp;
  }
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

ankle_j5j6 AnkleAnalyticalSolver::RlConvertPos(const ankle_pr &kp, const ankle_pr &pr_err) {
  if (kp[0] <= 0 || kp[1] <= 0 || kp[0] > 1500 || kp[1] > 1500) {
    // std::cerr << "Error in RlConvertPos() kp should be in range (0, 1500]" << std::endl;
    return {0, 0};
  }

  if (std::abs(pr_err[0]) > 15 || std::abs(pr_err[1]) > 15) {
    // std::cerr << "Error in RlConvertPos() pr_err should be in range (-15, 15), now we get : " << pr_err << std::endl;
    return {0, 0};
  }

  mat22d Kp;
  Kp[0][1] = 0;
  Kp[1][0] = 0;
  Kp[0][0] = kp[0];
  Kp[1][1] = kp[1];
  ankle_j5j6 result = mat22dProduct(mat22dMulmat22d(mat22dMulmat22d(mat22dInverse(Kp), mat22dTranspose(impl_->jacobi)), Kp), pr_err);
  if (impl_->leg_index == 0) {
    double temp = result[0];
    result[0] = result[1];
    result[1] = temp;
  }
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
