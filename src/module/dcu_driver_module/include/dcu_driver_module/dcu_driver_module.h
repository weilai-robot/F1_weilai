// Copyright (c) 2023, AgiBot Inc.
// All rights reserved.

#pragma once

// cpp
#include <array>
#include <atomic>
#include <chrono>
#include <future>
#include <mutex>
#include <thread>
#include <unordered_map>

// projects
#include "aimrt_module_cpp_interface/module_base.h"
#include "dcu_driver_module/ankle_motor_guard.h"
#include "dcu_driver_module/ankle_transmission.h"
#include "dcu_driver_module/wrist_transmission.h"
#include "dcu_driver_module/lumbar_transmission.h"
#include "dcu_driver_module/config_parse.h"
#include "dcu_driver_module/xyber_controller/xyber_api/include/xyber_controller.h"
#include "my_ros2_proto/msg/joint_command.hpp"

namespace xyber_x1_infer::dcu_driver_module {

class DcuDriverModule : public aimrt::ModuleBase {
 public:
  DcuDriverModule() = default;
  ~DcuDriverModule() override = default;

  bool Initialize(aimrt::CoreRef core) override;
  bool Start() override;
  void Shutdown() override;

  enum class LoggingStopReason { kNone, kTransmissionFault, kFeedbackTimeout, kDriverShutdown };
  static LoggingStopReason GetLoggingStopReason();
  static LoggingStopReason TakeLoggingStopEvent();
  static bool IsImuHealthy();

 private:
  [[nodiscard]] aimrt::ModuleInfo Info() const override {
    return aimrt::ModuleInfo{.name = "DcuDriverModule"};
  }

 private:
  bool InitDcu(YAML::Node& cfg_node);
  bool InitTransmission(YAML::Node& cfg_node);

  void PublishLoop();
  void ApplyAnkleMotorGuard();
  void UpdateLoggingFeedbackHealth();
  void UpdateImuHealth(const xyber::DcuImu& imu);
  static void SetLoggingStopReason(LoggingStopReason reason);
  auto GetLogger() { return core_.GetLogger(); }

  void JointCmdCallback(const std::shared_ptr<const my_ros2_proto::msg::JointCommand>& msg);

  // Caller holds rw_mtx_. A failed conversion latches until module restart.
  void StopActuatorsOnTransmissionFault(const char* reason = nullptr);

  // [测试新增] 新加的测试方法，非原版代码
  // Hold constant-speed MIT on all actuators each PublishLoop cycle.
  // Edit parameters inside ApplyTestAllMitCmd() directly for bring-up.
  void ApplyTestAllMitCmd();

 private:
  bool actuator_debug_ = false;
  bool enable_actuator_ = false;
  double publish_frequecy_ = 100.0f;
  std::atomic_bool is_running_ = false;
  std::atomic_bool transmission_fault_ = false;
  std::string imu_dcu_name_;
  bool apply_imu_offset_on_start_ = false;
  std::chrono::milliseconds diag_feedback_timeout_{0};
  std::chrono::milliseconds imu_freeze_timeout_{100};
  bool imu_has_sample_ = false;
  bool imu_tilt_checked_ = false;
  std::array<float, 10> last_imu_raw_{};
  std::chrono::steady_clock::time_point last_imu_change_time_{};
  std::vector<std::string> diag_feedback_slaves_;
  std::mutex rw_mtx_;
  std::thread publish_thread_;
  std::vector<std::string> joint_name_list_;
  std::vector<std::string> actuator_name_list_;
  std::unordered_map<std::string, DataSpace> joint_data_space_;
  std::unordered_map<std::string, DataSpace> actuator_data_space_;

  struct GuardedAnkleMotor {
    AnkleParallelTransmission::MotorBounds bounds;
    double applied_effort = 0.0;

    bool InTorqueMode() const {
      return bounds.data->cmd.kp == 0.0 && bounds.data->cmd.kd == 0.0;
    }
  };
  bool ankle_motor_guard_enabled_ = false;
  bool ankle_guard_command_active_ = false;
  AnkleMotorGuard ankle_motor_guard_;
  std::unordered_map<std::string, GuardedAnkleMotor> guarded_ankle_motors_;

  aimrt::CoreRef core_;
  aimrt::channel::PublisherRef pub_imu_;
  aimrt::channel::PublisherRef pub_joint_state_;
  aimrt::channel::PublisherRef pub_actuator_cmd_;
  aimrt::channel::PublisherRef pub_actuator_state_;
  aimrt::channel::SubscriberRef sub_joint_cmd_;

  YAML::EthercatConfig ecat_cfg_;
  YAML::DcuNetworkConfig dcu_network_cfg_;
  TransimissionManager transmission_;
  xyber::XyberControllerPtr xyber_ctrl_;
};

}  // namespace xyber_x1_infer::dcu_driver_module
