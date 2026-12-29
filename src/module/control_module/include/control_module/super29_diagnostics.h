#pragma once

#include <array>
#include <atomic>
#include <cstdint>
#include <semaphore>
#include <string>
#include <string_view>
#include <thread>
#include <vector>

#include "control_module/super29_observation.h"

namespace xyber_x1_infer::rl_control_module {

struct Super29DiagnosticFrame {
  using JointValues = std::array<double, Super29Observation::kJoints>;
  using Triple = std::array<double, 3>;
  static constexpr std::array<std::string_view, 15> kActuatorNames{
      "left_hip_pitch_actuator", "left_hip_roll_actuator", "left_hip_yaw_actuator",
      "left_knee_pitch_actuator", "left_ankle_left_actuator", "left_ankle_right_actuator",
      "right_hip_pitch_actuator", "right_hip_roll_actuator", "right_hip_yaw_actuator",
      "right_knee_pitch_actuator", "right_ankle_left_actuator", "right_ankle_right_actuator",
      "lumbar_left_actuator", "lumbar_right_actuator", "lumbar_yaw_actuator"};
  using ActuatorValues = std::array<double, kActuatorNames.size()>;

  std::int64_t mode_start_ns{};
  std::int64_t timestamp_ns{};
  std::uint64_t requested_frame{};
  double elapsed_s{}, inference_ms{};
  double actuator_cmd_age_ms{}, actuator_state_age_ms{};
  bool inference_valid{};
  bool joy_fresh{};
  bool rt_active{};
  double rt_vx{}, rt_wz{};
  Super29Observation::Input input{};
  Triple requested{}, command{}, imu_gyro{}, imu_accel{}, gravity{}, angular_velocity{};
  std::array<double, 4> imu_quaternion{};
  std::array<float, Super29Observation::kJoints> actions{};
  JointValues position{}, velocity{}, effort{}, target_raw{}, target_limited{};
  JointValues previous_cmd_position{}, previous_cmd_velocity{}, previous_cmd_effort{};
  JointValues previous_cmd_kp{}, previous_cmd_kd{};
  ActuatorValues actuator_cmd_effort{}, actuator_state_effort{};
};

class Super29Diagnostics {
 public:
  explicit Super29Diagnostics(const std::vector<std::string>& joint_names,
                              std::string model_name = "default");
  ~Super29Diagnostics();

  // The inference worker is the sole producer. Disk access is confined to Run().
  void Submit(const Super29DiagnosticFrame& frame);

 private:
  void Run(std::stop_token stop);

  static constexpr std::size_t kQueueSize = 1024;
  std::vector<std::string> joint_names_;
  std::string model_name_;
  std::vector<Super29DiagnosticFrame> queue_;
  std::atomic<std::size_t> read_{0}, write_{0};
  std::atomic<std::size_t> dropped_{0};
  std::counting_semaphore<> wake_{0};
  std::jthread worker_;
};

}  // namespace xyber_x1_infer::rl_control_module
