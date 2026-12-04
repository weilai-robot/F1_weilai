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

  void Start(Clock::time_point now) { Enter(Phase::Waiting, now); }
  void Cancel() { phase_ = Phase::Inactive; }
  bool Active() const { return phase_ != Phase::Inactive; }

  // Continue through the ordinary zero-command slew before changing controllers.
  bool Update(Clock::time_point now, bool joystick_connected, bool policy_ready) {
    switch (phase_) {
      case Phase::Inactive:
        break;
      case Phase::Waiting:
        if (!joystick_connected) {
          Enter(Phase::Settling, now);
        } else if (now - phase_started_ >= std::chrono::seconds(5)) {
          Enter(policy_ready ? Phase::Forward : Phase::Settling, now);
        }
        break;
      case Phase::Forward:
        if (!joystick_connected || !policy_ready || now - phase_started_ >= std::chrono::seconds(5)) {
          Enter(Phase::Settling, now);
        }
        break;
      case Phase::Settling:
        return policy_ready && now - phase_started_ >= std::chrono::seconds(8);
    }
    return false;
  }

  std::optional<double> ForwardCommand() const {
    if (!Active()) {
      return std::nullopt;
    }
    return phase_ == Phase::Forward ? 0.60 : 0.0;
  }

 private:
  enum class Phase { Inactive, Waiting, Forward, Settling };

  void Enter(Phase phase, Clock::time_point now) {
    phase_ = phase;
    phase_started_ = now;
  }

  Phase phase_{Phase::Inactive};
  Clock::time_point phase_started_{};
};

}  // namespace xyber_x1_infer::rl_control_module
