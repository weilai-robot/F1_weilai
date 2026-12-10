#pragma once

#include <algorithm>
#include <array>
#include <cmath>

namespace xyber_x1_infer::rl_control_module {

// F1 并联脚踝双层保护：宽松 50 Hz 目标限幅 + 1 kHz 实测状态耦合边界软墙。
// 设计原则：
//   1. 脚踝为力矩 PD 控制，策略通过 (target - q) 输出正常步行平衡力矩，
//      因此目标层采用宽松限幅（pitch [-0.45, +0.50], roll [-0.40, +0.40]），避免误削正常力矩；
//   2. 依据 ankle_f1.yaml 的几何逆解与 FK 查表域标定，由 1 kHz 实测状态耦合软墙守住物理安全边界，
//      在安全内区输出恒为 0，仅当实测角逼近奇异/越表区时施加高刚度阻尼回推。
class Super29AnkleGuard {
 public:
  struct Config {
    bool enabled{true};
    double pitch_min{-0.45};        // 50 Hz 目标俯仰宽松下限 [rad]
    double pitch_max{0.50};         // 50 Hz 目标俯仰宽松上限 [rad]
    double roll_abs_max{0.40};      // 50 Hz 目标横滚宽松幅值上限 [rad]
    double wall_roll_abs{0.24};     // 1 kHz 软墙触发横滚边界 [rad]
    double wall_pitch_min{-0.40};   // 1 kHz 软墙触发俯仰下边界（roll=0 时）[rad]
    double wall_pitch_max{0.44};    // 1 kHz 软墙触发俯仰上边界（roll=0 时）[rad]
    double wall_kp{300.0};          // 越界回推刚度 [N*m/rad]
    double wall_kd{12.0};           // 越界外冲附加阻尼 [N*m*s/rad]
  };

  void Configure(const Config& config) { config_ = config; }
  bool Enabled() const { return config_.enabled; }

  // 50 Hz 策略目标宽松限幅：仅拦截极端离谱目标，不削减正常支撑脚横向 PD 平衡力矩。
  void ClampTarget(double& target_pitch, double& target_roll) const {
    if (!config_.enabled) {
      return;
    }
    target_pitch = std::clamp(target_pitch, config_.pitch_min, config_.pitch_max);
    target_roll = std::clamp(target_roll, -config_.roll_abs_max, config_.roll_abs_max);
  }

  // 1 kHz 实测状态软墙：仅当实测脚踝受外力冲击进入边界缓冲区时施加向内回推力矩，
  // 正常步行区间内输出恒为 0，不影响策略跟踪手感。
  std::array<double, 2> SoftWallTorque(double q_pitch, double dq_pitch,
                                       double q_roll, double dq_roll) const {
    if (!config_.enabled) {
      return {0.0, 0.0};
    }
    double tau_pitch = 0.0;
    double tau_roll = 0.0;

    // 1. 横滚硬边界缓冲
    if (q_roll > config_.wall_roll_abs) {
      const double pen = q_roll - config_.wall_roll_abs;
      tau_roll -= config_.wall_kp * pen + config_.wall_kd * std::max(0.0, dq_roll);
    } else if (q_roll < -config_.wall_roll_abs) {
      const double pen = -config_.wall_roll_abs - q_roll;
      tau_roll += config_.wall_kp * pen + config_.wall_kd * std::max(0.0, -dq_roll);
    }

    // 2. 俯仰-横滚耦合斜边缓冲（避免高俯仰与高横滚叠加触发曲柄奇异或 FK 越表）
    const double abs_roll = std::abs(q_roll);
    const double coupled_lo = -0.50 + 0.60 * abs_roll;
    const double coupled_hi = 0.56 - 0.70 * abs_roll;
    const double pitch_lo = std::max(config_.wall_pitch_min, coupled_lo);
    const double pitch_hi = std::min(config_.wall_pitch_max, coupled_hi);
    const double roll_sign = q_roll > 0.0 ? 1.0 : (q_roll < 0.0 ? -1.0 : 0.0);

    if (q_pitch < pitch_lo) {
      const double pen = pitch_lo - q_pitch;
      const double outward_vel =
          (coupled_lo > config_.wall_pitch_min) ? (-dq_pitch + 0.60 * roll_sign * dq_roll)
                                                : -dq_pitch;
      const double force = config_.wall_kp * pen + config_.wall_kd * std::max(0.0, outward_vel);
      tau_pitch += force;
      if (coupled_lo > config_.wall_pitch_min && roll_sign != 0.0) {
        tau_roll -= 0.60 * roll_sign * force;
      }
    } else if (q_pitch > pitch_hi) {
      const double pen = q_pitch - pitch_hi;
      const double outward_vel =
          (coupled_hi < config_.wall_pitch_max) ? (dq_pitch + 0.70 * roll_sign * dq_roll)
                                                : dq_pitch;
      const double force = config_.wall_kp * pen + config_.wall_kd * std::max(0.0, outward_vel);
      tau_pitch -= force;
      if (coupled_hi < config_.wall_pitch_max && roll_sign != 0.0) {
        tau_roll -= 0.70 * roll_sign * force;
      }
    }

    return {tau_pitch, tau_roll};
  }

 private:
  Config config_{};
};

}  // namespace xyber_x1_infer::rl_control_module
