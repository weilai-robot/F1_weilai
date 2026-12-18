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

  void Start(Clock::time_point now) { Enter(Phase::Waiting, now); }
  void Cancel() { phase_ = Phase::Inactive; }
  bool Active() const { return phase_ != Phase::Inactive; }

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
  Clock::time_point phase_started_{};
};

class Super29LtJog {
 public:
  using Clock = std::chrono::steady_clock;

  // LT 定时原地踏步流程参数（0 速等待 → 原地踏步 run_mode=1 → 零速停稳后保持 super_29 主动平衡站立）。
  struct Config {
    double wait_seconds{5.0};
    double jog_seconds{5.0};
    double settle_seconds{8.0};
    bool auto_return_stand{false};
  };

  enum class Action { None, FinishHold, ReturnStand };

  void Configure(const Config& config) { config_ = config; }
  const Config& GetConfig() const { return config_; }

  void Start(Clock::time_point now) { Enter(Phase::Waiting, now); }
  void Cancel() { phase_ = Phase::Inactive; }
  bool Active() const { return phase_ != Phase::Inactive; }
  bool InplaceJog() const { return phase_ == Phase::Jogging; }

  Action Update(Clock::time_point now, bool trigger_connected, bool policy_ready) {
    const double elapsed = std::chrono::duration<double>(now - phase_started_).count();
    switch (phase_) {
      case Phase::Inactive:
        break;
      case Phase::Waiting:
        if (!trigger_connected) {
          Enter(Phase::Settling, now);
        } else if (elapsed >= config_.wait_seconds) {
          Enter(policy_ready ? Phase::Jogging : Phase::Settling, now);
        }
        break;
      case Phase::Jogging:
        if (!trigger_connected || !policy_ready || elapsed >= config_.jog_seconds) {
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

 private:
  enum class Phase { Inactive, Waiting, Jogging, Settling };

  void Enter(Phase phase, Clock::time_point now) {
    phase_ = phase;
    phase_started_ = now;
  }

  Config config_{};
  Phase phase_{Phase::Inactive};
  Clock::time_point phase_started_{};
};

}  // namespace xyber_x1_infer::rl_control_module
