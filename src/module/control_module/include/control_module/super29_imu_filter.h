#pragma once

#include <chrono>
#include <cmath>

#include <eigen3/Eigen/Core>
#include <eigen3/Eigen/Geometry>

namespace xyber_x1_infer::rl_control_module {

// 上位机门控 Mahony 重力估计器（仅使用陀螺仪与加速度计，消除 DCU 固件四元数假倾角偏置）。
// 坐标系约定：直立静止时加速度计读数指向 +Z（约 +9.81 m/s^2），策略重力投影指向 -Z（[0, 0, -1]）。
class Super29GravityFilter {
 public:
  using Clock = std::chrono::steady_clock;

  struct Config {
    double kp{1.0};            // 加速度计静止修正增益 [rad/s]
    double accel_sigma{0.8};   // 高斯门控模长标准差 [m/s^2]，冲击时自动降权
    double gravity_norm{9.81}; // 标称重力加速度模长 [m/s^2]
    double max_dt_s{0.20};     // 允许连续积分的最大时间间隔 [s]
  };

  void Configure(const Config& config) { config_ = config; }

  void Reset() {
    initialized_ = false;
    last_time_ = Clock::time_point{};
    gravity_ = Eigen::Vector3d(0.0, 0.0, -1.0);
  }

  // 在每次收到 /imu/data 时持续更新（含 stand 阶段），保证切入 super_29 时零跳变且已收敛。
  bool Update(const Eigen::Vector3d& gyro_rad_s, const Eigen::Vector3d& accel_m_s2,
              Clock::time_point now) {
    if (!gyro_rad_s.allFinite() || !accel_m_s2.allFinite()) {
      return initialized_;
    }
    const double accel_norm = accel_m_s2.norm();
    const bool accel_usable = std::isfinite(accel_norm) && accel_norm > 1.0;

    if (!initialized_) {
      if (!accel_usable) {
        return false;
      }
      gravity_ = -accel_m_s2 / accel_norm;
      last_time_ = now;
      initialized_ = true;
      return true;
    }

    const double dt = std::chrono::duration<double>(now - last_time_).count();
    last_time_ = now;
    if (dt <= 0.0) {
      return true;
    }
    if (dt > config_.max_dt_s) {
      // IMU 断流恢复后，若当前接近静止重力则重新对齐，避免长时间大步长积分失真。
      if (accel_usable && std::abs(accel_norm - config_.gravity_norm) < 2.5) {
        gravity_ = -accel_m_s2 / accel_norm;
      }
      return true;
    }

    // 1. 高斯门控计算加速度计修正项：仅在 |a| 接近 1g 时拉向 -a/|a|，步行落地冲击时自动关闭。
    Eigen::Vector3d omega_eff = gyro_rad_s;
    if (accel_usable) {
      const Eigen::Vector3d g_acc = -accel_m_s2 / accel_norm;
      const double delta = accel_norm - config_.gravity_norm;
      const double ratio = delta / config_.accel_sigma;
      const double gate = std::exp(-0.5 * ratio * ratio);
      const double kp_eff = config_.kp * gate;
      // 误差轴 e = g × g_acc，代入 dg/dt = -omega_eff × g 可将 g 沿最短弧拉向 g_acc。
      omega_eff -= kp_eff * gravity_.cross(g_acc);
    }

    // 2. 精确 Rodrigues 旋转步进：dg/dt = -omega_eff × g。
    const double omega_norm = omega_eff.norm();
    const double theta = omega_norm * dt;
    if (theta > 1e-12) {
      const Eigen::Vector3d axis = omega_eff / omega_norm;
      const double c = std::cos(theta);
      const double s = std::sin(theta);
      gravity_ = gravity_ * c - axis.cross(gravity_) * s +
                 axis * (axis.dot(gravity_) * (1.0 - c));
    }

    const double g_norm = gravity_.norm();
    if (std::isfinite(g_norm) && g_norm > 1e-6) {
      gravity_ /= g_norm;
    } else {
      Reset();
    }
    return initialized_;
  }

  bool Valid() const { return initialized_; }
  Eigen::Vector3d Gravity() const { return gravity_; }

 private:
  Config config_{};
  bool initialized_{false};
  Clock::time_point last_time_{};
  Eigen::Vector3d gravity_{0.0, 0.0, -1.0};
};

}  // namespace xyber_x1_infer::rl_control_module
