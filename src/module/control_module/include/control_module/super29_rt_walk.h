#pragma once

#include <chrono>
#include <cmath>
#include <optional>
#include <utility>

namespace xyber_x1_infer::rl_control_module {

class Super29RtTrigger {
 public:
  using Clock = std::chrono::steady_clock;

  bool Observe(float value, Clock::time_point now) {
    if (!std::isfinite(value) || value < 0.0f || value > 1.0f) {
      last_sample_.reset();
      armed_ = false;
      return false;
    }
    if (!Connected(now)) {
      armed_ = false;
    }
    last_sample_ = now;
    if (value <= 0.30f) {
      armed_ = true;
    }
    return value >= 0.70f && std::exchange(armed_, false);
  }

  bool Connected(Clock::time_point now) const {
    return last_sample_ && now - *last_sample_ < std::chrono::milliseconds(250);
  }

 private:
  std::optional<Clock::time_point> last_sample_;
  bool armed_{};
};

class Super29RtWalk {
 public:
  using Clock = std::chrono::steady_clock;

  // RT 定时行走允许在 YAML 中直接调节的速度与加速时间安全范围（对齐 f1_walk 策略训练范围，独立于摇杆限幅）。
  static constexpr double kMinForwardSpeedMps = -0.70;
  static constexpr double kMaxForwardSpeedMps = 1.10;
  static constexpr double kMinAccelSeconds = 0.0;
  static constexpr double kMaxAccelSeconds = 2.0;
  static constexpr double kMaxYawHoldRateRadS = 0.60;

  // LT 直线行走偏航闭环纠偏参数（其余等待/行走/停稳时长与速度全部复用 Config）。
  struct YawHoldConfig {
    double kp{1.5};               // 偏航角比例增益 [rad/s per rad]
    double kd{0.10};              // 偏航角速度阻尼增益 [s]
    double deadband_deg{1.0};     // 偏航软死区 [deg]
    double max_yaw_rate{0.45};    // 纠偏最大角速度指令 [rad/s]
  };

  // RT 定时前进流程参数（支持由 YAML 配置，默认完成后保持在 super_29 主动平衡站立）。
  struct Config {
    double wait_seconds{5.0};
    double forward_seconds{5.0};
    double settle_seconds{8.0};
    double forward_speed_mps{0.60};
    double accel_seconds{0.0};  // RT 起步加速到 forward_speed 的时长 [s]，范围 [0.0, 2.0]（0 为瞬时阶跃）
    bool auto_return_stand{false};
  };

  enum class Action { None, FinishHold, ReturnStand };

  void Configure(const Config& config) { config_ = config; }
  const Config& GetConfig() const { return config_; }

  void Start(Clock::time_point now, bool yaw_hold = false) {
    yaw_hold_ = yaw_hold;
    Enter(Phase::Waiting, now);
  }
  void Cancel() {
    phase_ = Phase::Inactive;
    yaw_hold_ = false;
  }
  bool Active() const { return phase_ != Phase::Inactive; }
  bool YawHoldEnabled() const { return Active() && yaw_hold_; }
  // 仅在 LT 流程的 Forward 行进阶段开启偏航闭环纠偏，等待与停稳阶段不输出偏航指令。
  bool YawHoldActive() const { return phase_ == Phase::Forward && yaw_hold_; }

  // 在零速稳态收敛后再结束 RT 流程，避免高速中突切模式或盲切开环 stand 跌倒。
  Action Update(Clock::time_point now, bool joystick_connected, bool policy_ready) {
    const double elapsed = std::chrono::duration<double>(now - phase_started_).count();
    switch (phase_) {
      case Phase::Inactive:
        break;
      case Phase::Waiting:
        if (!joystick_connected) {
          Enter(Phase::Settling, now);
        } else if (elapsed >= config_.wait_seconds) {
          Enter(policy_ready ? Phase::Forward : Phase::Settling, now);
        }
        break;
      case Phase::Forward:
        if (!joystick_connected || !policy_ready || elapsed >= config_.forward_seconds) {
          Enter(Phase::Settling, now);
        }
        break;
      case Phase::Settling:
        if (policy_ready && elapsed >= config_.settle_seconds) {
          return config_.auto_return_stand ? Action::ReturnStand : Action::FinishHold;
        }
        break;
    }
    return Action::None;
  }

  std::optional<double> ForwardCommand() const {
    if (!Active()) {
      return std::nullopt;
    }
    return phase_ == Phase::Forward ? config_.forward_speed_mps : 0.0;
  }

 private:
  enum class Phase { Inactive, Waiting, Forward, Settling };

  void Enter(Phase phase, Clock::time_point now) {
    phase_ = phase;
    phase_started_ = now;
  }

  Config config_{};
  Phase phase_{Phase::Inactive};
  bool yaw_hold_{false};
  Clock::time_point phase_started_{};
};

}  // namespace xyber_x1_infer::rl_control_module
