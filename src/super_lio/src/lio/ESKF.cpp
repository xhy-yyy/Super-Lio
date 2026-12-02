#include "lio/ESKF.h"

#include <algorithm>
#include <cmath>
#include <iomanip>

#include "basic/logs.h"

using namespace BASIC;

namespace LI2Sup{

/// [1] SEfB: P195：（7.37a） P203: (7.76a) (7.77a)  P220: Table 7-2 
/// [2] VSLAM14: P71: (4.26)  P73: (4.32)
/// [3] Proportional Derivative (PD) Control on the Euclidean Group.  A_matrix
/// [1] = [2] <===> [3]

static inline M3d RightJacobianSO3(const V3& ang_vel, const scalar& dt) {
  const V3d w = ang_vel.template cast<double>();
  const double dt_d = static_cast<double>(dt);
  M3d Jr = M3d::Identity();
  if (!w.allFinite() || !std::isfinite(dt_d)) {
    return Jr;
  }
  const V3d phi = w * dt_d;
  const double theta = phi.norm();
  if (!std::isfinite(theta)) {
    return Jr;
  }
  M3d K;
  K << 0.0,     -phi.z(),  phi.y(),
       phi.z(),  0.0,     -phi.x(),
      -phi.y(),  phi.x(),  0.0;

  const M3d K2 = K * K;
  double A, B;
  // J_r(phi) = I - A * phi^ + B * phi^2
  // A = (1 - cos(theta)) / theta^2
  // B = (theta - sin(theta)) / theta^3
  if (theta < 1e-6) {  // Taylor expansion to avoid small angle numerical reduction
    const double theta2 = theta * theta;
    const double theta4 = theta2 * theta2;
    A = 0.5 - theta2 / 24.0 + theta4 / 720.0;
    B = 1.0 / 6.0 - theta2 / 120.0 + theta4 / 5040.0;
  } else {
    const double theta2 = theta * theta;
    const double theta3 = theta2 * theta;
    A = (1.0 - std::cos(theta)) / theta2;
    B = (theta - std::sin(theta)) / theta3;
  }
  Jr = M3d::Identity() - A * K + B * K2;
  return Jr;
}


/// left jacobian
M3d A_matrix(const V3 & v){
  M3d res;
  double squaredNorm = v[0] * v[0] + v[1] * v[1] + v[2] * v[2];
	double norm = std::sqrt(squaredNorm);
	if(norm < 1e-6){
		res = M3d::Identity();
	}
	else{
    M3d K;
    K << 0.0, -v[2], v[1], v[2], 0.0, -v[0], -v[1], v[0], 0.0;
		res = M3d::Identity() + (1 - std::cos(norm)) / squaredNorm * K 
        + (1 - std::sin(norm) / norm) / squaredNorm * K * K;
	}
  return res;
}


void ESKF::SetInitialConditions(Options options, const V3& init_bg, 
                                const V3& init_ba, const float imu_scale,
                                const V3& gravity) 
{
  BuildNoise(options);
  options_ = options;
  bg_ = init_bg;
  ba_ = init_ba;
  g_ = gravity;
  imu_scale_ = imu_scale;

  P_ = 1e-4 * M18::Identity();
  P_.template block<3, 3>(0, 0) = 0.1 * M_PI / 180.0 * M3::Identity();   // r
  // 加速度计零偏与重力方向的初始不确定度。静止初始化分不开两者（零偏 b 会让世界系歪 b/g），
  // 给足不确定度后，起飞后一有转动滤波器就能很快把两者估出来。
  const scalar acc_var = static_cast<scalar>(g_init_acc_bias_std * g_init_acc_bias_std);
  P_.template block<3, 3>(12, 12) = acc_var * M3::Identity();   // ba
  P_.template block<3, 3>(15, 15) = acc_var * M3::Identity();   // g

}


void ESKF::SetX(const SysState& x) {
  if (!init_) level_origin_ = x.p.cast<double>();
  last_imu_time_ = x.timestamp;
  current_time_ = last_imu_time_;
  R_ = x.R;
  p_ = x.p;
  v_ = x.v;
  bg_ = x.bg;
  ba_ = x.ba;
  fw_R_ = R_;
  fw_p_ = p_;
  fw_v_ = v_;
}

void ESKF::SetImuAnchor(const IMUData& imu) {
  last_imu_ = imu;
  last_imu_time_ = imu.secs;
  current_time_ = imu.secs;
  SetLastObsTime(imu.secs);
  fw_R_ = R_;
  fw_p_ = p_;
  fw_v_ = v_;
  forward_last_imu_ = imu;
  forward_time_ = imu.secs;
  if (!init_) last_lidar_fix_time_ = imu.secs;
}

void ESKF::RestartPropagation(const IMUData& imu) {
  const double gap = imu.secs - current_time_;
  const double limit = g_max_imu_only_time > 0.0 ? g_max_imu_only_time : 0.5;
  const double dt = std::clamp(gap, 0.0, limit);
  p_ += v_ * dt;
  if (gap > limit) {
    v_.setZero();
  } else {
    const V3 gyro = 0.5 * (last_imu_.gyr + imu.gyr) - bg_;
    const SO3 end_rotation = R_ * SO3::Exp(gyro, dt);
    const V3 acc_start = R_.R() * (imu_scale_ * last_imu_.acc - ba_);
    const V3 acc_end = end_rotation.R() * (imu_scale_ * imu.acc - ba_);
    const V3 acc = 0.5 * (acc_start + acc_end) + g_;
    p_ += 0.5 * acc * dt * dt;
    v_ += acc * dt;
    R_ = end_rotation;
  }

  const double uncertainty = dt * dt;
  P_.diagonal().template segment<3>(0).array() += 0.09 * uncertainty;
  P_.diagonal().template segment<3>(3).array() += uncertainty;
  P_.diagonal().template segment<3>(6).array() += 4.0 * uncertainty;
  SetImuAnchor(imu);
  last_lidar_fix_time_ = -1;
}


void ESKF::InflateForImuGap(double missing) {
  // 缺失的 IMU 用两端线性插值代替。按缺失时长 t 计入插值误差：姿态 1 rad/s·t、
  // 位置 0.5 m/s·t、速度 2 m/s²·t（均为 1σ），使断档期间的雷达观测占主导。
  if (missing <= 0.0) return;
  P_.diagonal().template segment<3>(0).array() += std::pow(1.0 * missing, 2);
  P_.diagonal().template segment<3>(3).array() += std::pow(0.5 * missing, 2);
  P_.diagonal().template segment<3>(6).array() += std::pow(2.0 * missing, 2);
}


void ESKF::SetVerticalFromGround(const V3& up) {
  const V3 g_new = -static_cast<scalar>(g_gravity_norm) * up.normalized();
  ba_ += R_.R().transpose() * (g_new - g_);
  g_ = g_new;
  // 地面给出的竖直方向比静止加速度可靠得多：收紧重力方向的不确定度，飞行中主要去估零偏
  if (g_ground_gravity_std > 0.0) {
    const scalar var = static_cast<scalar>(g_ground_gravity_std * g_ground_gravity_std);
    P_.template block<3, 3>(15, 15) = var * M3::Identity();
  }
  UpdateLevel(true);
}

void ESKF::CalibrateMountTilt() {
  mount_R0_ = R_.R_.cast<double>();
  mount_calibrated_ = true;
  const Eigen::Matrix3d leveled = level_R_ * mount_R0_;
  const Eigen::Vector3d x_axis = leveled.col(0).normalized();
  const Eigen::Vector3d z_axis = leveled.col(2).normalized();
  constexpr double rad_to_deg = 180.0 / M_PI;
  const double tilt = std::atan2(std::hypot(z_axis.x(), z_axis.y()), z_axis.z()) * rad_to_deg;
  const double roll = std::atan2(leveled(2, 1), leveled(2, 2)) * rad_to_deg;
  const double pitch = std::atan2(-x_axis.z(), std::hypot(x_axis.x(), x_axis.y())) * rad_to_deg;
  LOG(INFO) << GREEN << std::fixed << std::setprecision(2)
            << "雷达安装倾角标定完成，总倾角 " << tilt << "°"
            << std::showpos << "，横滚偏移 " << roll << "°，俯仰偏移 " << pitch << "°"
            << RESET;
  if (std::abs(x_axis.z()) > 0.966) {   // x 轴与竖直方向夹角小于 15°
    LOG(WARNING) << "LiDAR x axis is nearly vertical, heading cannot be derived from it reliably";
  }
  ApplyMountTilt();
}

void ESKF::ApplyMountTilt() {
  // 机体系在雷达(IMU)系中的姿态。调平量更新时一并更新，保证"起飞时机体水平"始终成立。
  // 机头方向取雷达 x 轴在（调平后的）水平面上的投影：必须在调平后的坐标系里算，否则世界系
  // 的初始歪斜会按 tan(安装倾角) 折算成航向偏差，机体航向与输出世界系不一致。
  if (!mount_calibrated_) return;
  const Eigen::Matrix3d leveled = level_R_ * mount_R0_;
  const double yaw = std::atan2(leveled(1, 0), leveled(0, 0));
  const Eigen::Matrix3d body0 = Eigen::AngleAxisd(yaw, Eigen::Vector3d::UnitZ()).toRotationMatrix();
  g_odom_robo.R_ = (leveled.transpose() * body0).cast<scalar>();
}

void ESKF::UpdateLevel(bool snap) {
  if (!g_level_by_gravity) return;
  // 限速逼近"把估计重力转到正下方"的旋转，避免输出跳变；限幅防止异常估计
  const double kMaxRate = g_level_max_rate * M_PI / 180.0;   // rad/s
  constexpr double kMaxTilt = 5.0 * M_PI / 180.0;            // rad
  const double dt = level_time_ < 0.0 ? 0.0 : std::clamp(current_time_ - level_time_, 0.0, 1.0);
  level_time_ = current_time_;

  const Eigen::Vector3d g = g_.cast<double>().normalized();
  const Eigen::Vector3d down(0.0, 0.0, -1.0);
  const Eigen::Vector3d axis = g.cross(down);
  const double s = axis.norm();
  const Eigen::Vector3d target = s > 1e-9 ? Eigen::Vector3d(axis / s * std::atan2(s, g.dot(down)))
                                          : Eigen::Vector3d(Eigen::Vector3d::Zero());
  Eigen::Vector3d step = target - level_phi_;
  const double limit = kMaxRate * dt;
  if (!snap && step.norm() > limit) step *= limit / step.norm();
  level_phi_ += step;
  const double tilt = level_phi_.norm();
  if (tilt > kMaxTilt) level_phi_ *= kMaxTilt / tilt;
  level_R_ = tilt > 1e-12 ? Eigen::AngleAxisd(level_phi_.norm(), level_phi_.normalized()).toRotationMatrix()
                          : Eigen::Matrix3d(Eigen::Matrix3d::Identity());
  ApplyMountTilt();
}

void ESKF::LevelPose(M3& R, V3& p, V3& v) const {
  if (!g_level_by_gravity) return;
  const M3 L = level_R_.cast<scalar>();
  const V3 origin = level_origin_.cast<scalar>();
  R = L * R;
  p = L * (p - origin) + origin;
  v = L * v;
}

NavState ESKF::GetOutputState() const {
  M3 R = R_.R_;
  V3 p = p_, v = v_;
  LevelPose(R, p, v);
  return NavState(current_time_, SO3(R), p, v);
}


void ESKF::BuildNoise(const Options& options) {
  double et = options.gyro_var_;
  double ev = options.acce_var_;
  double eg = options.bias_gyro_var_;
  double ea = options.bias_acce_var_;

  double et2 = et;  // * et;
  double ev2 = ev;  // * ev;
  double eg2 = eg;  // * eg;
  double ea2 = ea;  // * ea;

  // set Q
  Q_.diagonal() << et2, et2, et2,    // ng: r
                   ev2, ev2, ev2,    // na: v  -> p
                   eg2, eg2, eg2,    // nbg: bg -> w -> r
                   ea2, ea2, ea2;    // nba: ba -> a -> v -> p
}

void ESKF::Update() {
  R_ = R_ * SO3::Exp(dx_.template block<3, 1>(0, 0));
  p_ += dx_.template block<3, 1>(3, 0);
  v_ += dx_.template block<3, 1>(6, 0);

  bg_ += dx_.template block<3, 1>(9, 0);
  ba_ += dx_.template block<3, 1>(12, 0);

  g_ += dx_.template block<3, 1>(15, 0);
  g_ = g_gravity_norm * (g_.normalized());
}


bool ESKF::AdvanceForward(const IMUData& imu, V3& acc, V3& gyr) {
  if (!init_ || last_lidar_fix_time_ < 0.0 ||
      (g_max_imu_only_time > 0.0 && imu.secs - last_lidar_fix_time_ > g_max_imu_only_time)) {
    return false;
  }

  /// first time predict
  if(forward_time_ < 0){
    forward_time_ = imu.secs;
    forward_last_imu_ = imu;
    return false;
  }

  double dt = imu.secs - forward_time_;

  if (dt <= 0.0 || dt > 0.2) {
    return false;
  }

  acc = 0.5 * (imu.acc + forward_last_imu_.acc);
  acc = imu_scale_ * acc;
  acc = acc - ba_;
  
  gyr = 0.5 * (imu.gyr + forward_last_imu_.gyr) - bg_;
  V3 new_p = fw_p_ + fw_v_ * dt + 0.5 * (fw_R_.R() * acc) * dt * dt + 0.5 * g_ * dt * dt;
  V3 new_v = fw_v_ + fw_R_.R() * acc * dt + g_ * dt;
  SO3 new_R = fw_R_ * SO3::Exp(gyr , dt);

  fw_R_ = new_R;
  fw_v_ = new_v;
  fw_p_ = new_p;
  forward_time_ = imu.secs;
  forward_last_imu_ = imu;
  return true;
}

void ESKF::ReplayForward(const std::deque<IMUData>& samples) {
  V3 acc, gyr;
  for (const auto& imu : samples) {
    if (imu.secs > forward_time_ && !AdvanceForward(imu, acc, gyr)) break;
  }
}

bool ESKF::Predict(const IMUData& imu, DynamicState& state_imu, DynamicState& state_robot) {
  V3 acc, gyr;
  if (!AdvanceForward(imu, acc, gyr)) return false;
  M3 R = fw_R_.R_;
  V3 p = fw_p_, v = fw_v_;
  LevelPose(R, p, v);
  state_imu.time = imu.secs;
  state_imu.R = R;
  state_imu.p = p;
  state_imu.v = v;
  state_imu.w = gyr;
  state_imu.a = acc;

  state_robot.time = imu.secs;
  state_robot.R = R * g_odom_robo.R_;
  state_robot.p = R * (-g_odom_robo.R_ * g_odom_robo.t_) + p;
  // todo: v, w, a

  return true;
}


bool ESKF::Predict(const IMUData& imu) {

  if(last_imu_time_ < 0){
    last_imu_time_ = imu.secs;
    last_imu_ = imu;
    return false;
  }

  if(imu.secs <= last_obs_time_){
    last_imu_time_ = imu.secs;
    last_imu_ = imu;
    return false;
  }
  
  current_time_ = imu.secs;

  double dt;
  if(last_imu_time_ < last_obs_time_){
    dt = imu.secs - last_obs_time_;
  }else if (imu.secs > current_obs_time_){
    dt = current_obs_time_ - last_imu_time_;
    current_time_ = current_obs_time_;
  }else{
    dt = imu.secs - last_imu_time_;
  }

  V3 acc = 0.5 * (imu.acc + last_imu_.acc);
  acc = imu_scale_ * acc;
  acc = acc - ba_;
  body_omega_ = 0.5 * (imu.gyr + last_imu_.gyr) - bg_;
  M3 Jr_dt = (dt * RightJacobianSO3(body_omega_, dt)).cast<scalar>();   // J_l(-phi) = J_r(phi)

  M3 R_m3 = R_.R_;
  M3 R_dt = R_m3 * dt;

  F_X f_x = F_X::Identity();
  f_x.template block<3, 3>(0, 0) = SO3::Exp(-body_omega_, dt).R_;
  f_x.template block<3, 3>(0, 9) = - Jr_dt;
  f_x.template block<3, 3>(3, 6) = M3::Identity() * dt;
  f_x.template block<3, 3>(6, 0) = - R_m3 * SO3::hat(acc) * dt;
  f_x.template block<3, 3>(6, 12) = - R_dt;
  f_x.template block<3, 3>(6, 15) = M3::Identity() * dt;
  

  F_W f_w = F_W::Zero();
  f_w.template block<3, 3>(0, 0) = - Jr_dt;
  f_w.template block<3, 3>(6, 3) = - R_dt;                 // v -> na
  f_w.template block<3, 3>(9, 6) = M3::Identity() * dt;    // ba
  f_w.template block<3, 3>(12, 9) = M3::Identity() * dt;   // bg

  P_ = f_x * P_ * f_x.transpose() + f_w * Q_ * f_w.transpose();

  global_acc_ = R_.R() * acc + g_;
  p_ = p_ + v_ * dt + 0.5 * global_acc_ * dt * dt;
  v_ = v_ + global_acc_ * dt;
  R_ = R_ * SO3::Exp(body_omega_, dt);

  last_imu_time_ = imu.secs;
  last_imu_ = imu;
  return true;
}


const int STATE_DIM = 18;
bool ESKF::UpdateObserve(ESKF::ObsFunc obs) {
  // propagated state
  SO3 R_pred = R_;
  V3  p_pred = p_;
  V3  v_pred = v_;
  V3  bg_pred = bg_;
  V3  ba_pred = ba_;
  V3  g_pred = g_;

  M18 P_pred = P_;

  M6 HTVH;
  V6 HTVr;

  M18 Pk = M18::Zero();
  M18 Qk = M18::Zero();
  M18 K_x = M18::Zero();

  need_converge_ = false;
  bool accepted = options_.num_iterations_ > 0;
  last_update_result_ = accepted ? UpdateResult::kAccepted : UpdateResult::kNoObservation;

  for (int iter = 0; iter < options_.num_iterations_; ++iter) {
    if (iter > 2) {
      need_converge_ = true;
    }

    obs(GetKFState(), HTVH, HTVr);
    if (!HTVH.allFinite() || !HTVr.allFinite()) {
      accepted = false;
      last_update_result_ = UpdateResult::kNumerical;
      break;
    }
    if (HTVH.trace() <= 0.0) {
      accepted = false;
      last_update_result_ = UpdateResult::kNoObservation;
      break;
    }

    V18 dx_prior = V18::Zero();
    dx_prior.template block<3,1>(0,0)  = (R_pred.inverse() * R_).log_vee();
    dx_prior.template block<3,1>(3,0)  = p_  - p_pred;
    dx_prior.template block<3,1>(6,0)  = v_  - v_pred;
    dx_prior.template block<3,1>(9,0)  = bg_ - bg_pred;
    dx_prior.template block<3,1>(12,0) = ba_ - ba_pred;
    dx_prior.template block<3,1>(15,0) = g_  - g_pred;

    M18 G_prior = M18::Identity();

    M3 J_prior = M3::Identity()
               - 0.5 * SO3::hat(dx_prior.template block<3,1>(0,0));

    G_prior.template block<3,3>(0,0) = J_prior;

    Pk = G_prior * P_pred * G_prior.transpose();

    dx_prior = G_prior * dx_prior;

    // H^T R^{-1} H
    M18 HTRH = M18::Zero();
    HTRH.template block<6,6>(0,0) = HTVH;

    const Eigen::LDLT<M18> prior(Pk);
    if (prior.info() != Eigen::Success || prior.vectorD().minCoeff() <= 0.0) {
      accepted = false;
      last_update_result_ = UpdateResult::kNumerical;
      break;
    }
    const M18 A = prior.solve(M18::Identity()) + HTRH;
    const Eigen::LDLT<M18> posterior(A);
    if (posterior.info() != Eigen::Success || posterior.vectorD().minCoeff() <= 0.0) {
      accepted = false;
      last_update_result_ = UpdateResult::kNumerical;
      break;
    }
    Qk = posterior.solve(M18::Identity());

    V18 b = V18::Zero();
    b.template head<6>() = HTVr;

    K_x = Qk * HTRH;

    // dx = K_h + (K_x - I) * dx_prior
    dx_ = Qk * b + (K_x - M18::Identity()) * dx_prior;
    if (!dx_.allFinite() || !Qk.allFinite()) {
      accepted = false;
      last_update_result_ = UpdateResult::kNumerical;
      break;
    }

    Update();

    if (dx_.lpNorm<Eigen::Infinity>() < options_.quit_eps_ && iter > 0) {
      break;
    }
  }

  if (!accepted) {
    R_ = R_pred;
    p_ = p_pred;
    v_ = v_pred;
    bg_ = bg_pred;
    ba_ = ba_pred;
    g_ = g_pred;
    dx_.setZero();
    SetLastObsTime(current_time_);
    return false;
  }

  P_ = Qk;

  M18 G_reset = M18::Identity();
  M3 J_reset = M3::Identity()
             - 0.5 * SO3::hat(dx_.template block<3,1>(0,0));

  G_reset.template block<3,3>(0,0) = J_reset;

  P_ = G_reset * P_ * G_reset.transpose();

  P_ = 0.5 * (P_ + P_.transpose());

  dx_.setZero();

  SetImuAnchor(last_imu_);
  last_lidar_fix_time_ = current_time_;
  UpdateLevel();
  return true;
}

}
