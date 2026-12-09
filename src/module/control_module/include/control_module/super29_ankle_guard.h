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

// 厚海绵垫脚踝临时补偿器（方案 A+B：脚踝 pitch PD 增益覆盖 + 1 kHz 速度门控骨盆俯仰前馈阻尼）。
// 用于在不重训、不撤厚海绵垫时抵消脚底海绵串联刚度折损与编码器盲区；撤垫后在 YAML 中置 enabled: false 即可一键关闭。
class Super29AnkleFoamComp {
 public:
  struct Config {
    bool enabled{false};
    double ankle_pitch_kp{85.0};       // 启用时覆盖左右脚踝 pitch 刚度 [N*m/rad]
    double ankle_pitch_kd{6.0};        // 启用时覆盖左右脚踝 pitch 阻尼 [N*m*s/rad]
    double pitch_ff_kp{100.0};         // 零速骨盆俯仰前馈增益（单脚）[N*m/rad]
    double pitch_ff_kd{10.0};          // 零速骨盆俯仰角速度阻尼（单脚）[N*m*s/rad]
    double pitch_ff_max_torque{20.0};  // 单脚前馈力矩限幅 [N*m]
    double cmd_fade_speed{0.25};       // 速度门控衰减阈值，|cmd|>=该值时平滑归零，避免干扰摆动腿
  };

  void Configure(const Config& config) { config_ = config; }
  bool Enabled() const { return config_.enabled; }
  const Config& GetConfig() const { return config_; }

  // 计算 1 kHz 单脚踝俯仰附加回正力矩（正值=跖屈推脚尖，抵抗身体前倾）。
  double PitchFeedforwardTorque(const std::array<double, 3>& gravity_pelvis,
                                const std::array<double, 3>& ang_vel_pelvis,
                                const std::array<double, 3>& cmd) const {
    if (!config_.enabled || -gravity_pelvis[2] <= 0.1) {
      return 0.0;
    }
    const double pelvis_pitch = std::atan2(gravity_pelvis[0], -gravity_pelvis[2]);
    const double wy = ang_vel_pelvis[1];
    if (!std::isfinite(pelvis_pitch) || !std::isfinite(wy)) {
      return 0.0;
    }
    // 速度门控权重：cmd=0 时为 1.0 全额补偿海绵前陷，进入行走后平滑归零以防摆动脚绊脚。
    const double cmd_mag = std::hypot(cmd[0], cmd[1]) + 0.5 * std::abs(cmd[2]);
    const double stand_weight =
        config_.cmd_fade_speed > 1e-6
            ? std::clamp(1.0 - cmd_mag / config_.cmd_fade_speed, 0.0, 1.0)
            : 1.0;
    const double raw_tau =
        stand_weight * (config_.pitch_ff_kp * pelvis_pitch + config_.pitch_ff_kd * wy);
    return std::clamp(raw_tau, -config_.pitch_ff_max_torque, config_.pitch_ff_max_torque);
  }

 private:
  Config config_{};
};

}  // namespace xyber_x1_infer::rl_control_module
