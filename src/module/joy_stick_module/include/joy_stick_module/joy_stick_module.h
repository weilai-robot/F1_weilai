// Copyright (c) 2023, AgiBot Inc.
// All rights reserved.
#pragma once
#include <future>
#include <atomic>

#include "aimrt_module_cpp_interface/module_base.h"
#include "joy_stick_module/joy.h"
#include "joy_stick_module/joy_vel_limiter.h"

namespace xyber_x1_infer::joy_stick_module {

struct FloatPub {
  std::string topic_name;
  std::vector<uint8_t> buttons;
  aimrt::channel::PublisherRef pub;
};

struct TwistPub {
  std::string topic_name;
  std::vector<uint8_t> buttons;
  std::map<std::string, uint8_t> axis;
  aimrt::channel::PublisherRef pub;
  aimrt::channel::PublisherRef pub_limiter;
  // 固定速度（walk_cmd_source=constant 时生效，忽略摇杆轴）
  bool use_constant_velocity = false;
  std::map<std::string, double> constant_velocity;
};

// 摇杆档位模式（每轴一档）：推过死区=固定档位速度，回中=0
struct GearModeConf {
  bool enabled{false};
  double deadzone{0.2};
  double x_scale{0.25};
  double x_neg_scale{0.0};
  double y_scale{0.15};
  double y_neg_scale{0.15};
  double z_scale{0.2};
  double z_neg_scale{0.2};
};

// 单轴值 → 档位速度（gear 模式）
inline double GearMapAxis(double axis_val, double deadzone, double pos_scale, double neg_scale) {
  if (axis_val > deadzone) return pos_scale;
  if (axis_val < -deadzone) return -neg_scale;
  return 0.0;
}

struct ServiceClient {
  std::string service_name;
  std::string interface_type;
  std::vector<uint8_t> buttons;
};

class JoyStickModule : public aimrt::ModuleBase {
 public:
  JoyStickModule() = default;
  ~JoyStickModule() override = default;

  [[nodiscard]] aimrt::ModuleInfo Info() const override {
    return aimrt::ModuleInfo{.name = "JoyStickModule"};
  }
  bool Initialize(aimrt::CoreRef core) override;
  bool Start() override;
  void Shutdown() override;

 private:
  auto GetLogger() { return core_.GetLogger(); }
  void MainLoop();

 private:
  aimrt::CoreRef core_;

  std::shared_ptr<Joy> joy_;
  std::atomic_bool run_flag_ = true;
  std::promise<void> stop_sig_;

  aimrt::executor::ExecutorRef executor_;
  aimrt::channel::SubscriberRef walk_active_sub_;
  aimrt::channel::PublisherRef walk_source_pub_;
  std::vector<FloatPub> float_pubs_;
  std::vector<TwistPub> twist_pubs_;
  std::vector<ServiceClient> srv_clients_;
  std::shared_ptr<JoyVelLimiter> limiter_ = nullptr;

  // walk 速度来源：walk_cmd_source=constant(true)→固定速度；gear(false)→摇杆档位
  bool walk_cmd_source_constant_{false};
  GearModeConf gear_mode_;

  std::atomic_bool walk_mode_active_{false};  // 由 ControlModule 确认

  uint32_t freq_{};
};

}  // namespace xyber_x1_infer::joy_stick_module
