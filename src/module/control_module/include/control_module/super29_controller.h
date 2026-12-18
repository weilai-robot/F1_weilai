#pragma once

#include <array>
#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <memory>
#include <optional>
#include <thread>

#include <onnxruntime/onnxruntime_cxx_api.h>

#include "control_module/controller_base.h"
#include "control_module/super29_ankle_guard.h"
#include "control_module/super29_diagnostics.h"
#include "control_module/super29_imu_filter.h"
#include "control_module/super29_observation.h"

namespace xyber_x1_infer::rl_control_module {

class Super29Controller final : public ControllerBase {
 public:
  explicit Super29Controller(bool use_sim_handles, int control_frequency);
  void Init(const YAML::Node& cfg) override;
  void RestartController() override;
  void SetImuData(const sensor_msgs::msg::Imu imu_data) override;
  void SetTransitionStartCommand(const my_ros2_proto::msg::JointCommand& previous,
                                 int32_t control_frequency) override;
  void SetActuatorCommand(std::shared_ptr<const my_ros2_proto::msg::JointCommand> command);
  void SetActuatorState(std::shared_ptr<const sensor_msgs::msg::JointState> state);
  void SetAutomaticForward(std::optional<double> forward) { automatic_forward_ = forward; }
  void SetAutomaticForwardAccelSeconds(double accel_seconds) {
    rt_accel_seconds_ = accel_seconds;
  }
  void SetInplaceJog(bool enabled) { automatic_inplace_ = enabled; }
  bool SupportsInplace() const { return supports_inplace_; }
  bool ReadyForRtWalk() const {
    return started_ && fault_ == Fault::None && handover_tick_ >= handover_steps_;
  }
  void Update() override;
  my_ros2_proto::msg::JointCommand GetJointCmdData() override;

 private:
  using Clock = std::chrono::steady_clock;
  static constexpr auto kJoints = Super29Observation::kJoints;
  static constexpr int kPolicyHz = 50;
  static constexpr auto kDiagnosticsDuration = std::chrono::seconds{20};
  enum class Fault { None, PassiveDamping, ZeroEffort };

  bool ReadFeedback(Clock::time_point now);
  void QueueInference(Clock::time_point now);
  void CollectInference(Clock::time_point now);
  void InferenceLoop(std::stop_token stop);
  void Latch(Fault fault, const char* reason);

  struct Joint {
    double q0, scale, kp, kd, effort, lower, upper;
    bool torque;
  };
  struct LumbarGuardConfig {
    double roll_min{-0.31};            // 腰部横滚实测急停下限 [rad]
    double roll_max{0.295};            // 腰部横滚实测急停上限 [rad]
    double pitch_min{-0.22};           // 腰部俯仰实测急停下限 [rad]
    double pitch_max{0.75};            // 腰部俯仰实测急停上限 [rad]
    int debounce_ticks{50};            // 连续越限防抖周期数（1 kHz 下 50 = 50 ms）
    double return_vel_threshold{0.10}; // 向安全区内回拉速度阈值 [rad/s]，超过则不累加计数
  };
  std::array<Joint, kJoints> joints_{};
  LumbarGuardConfig lumbar_guard_{};
  std::array<double, kJoints> q_{}, dq_{}, joint_effort_{}, target_{};
  std::array<float, kJoints> action_{};
  std::array<std::size_t, 3> lumbar_{};
  std::array<std::size_t, 2> left_ankle_{}, right_ankle_{};
  std::array<double, 3> gravity_{}, angular_velocity_{}, gyro_bias_{};
  Super29GravityFilter gravity_filter_;
  Super29AnkleGuard ankle_guard_;
  std::array<double, 4> imu_quaternion_{};
  std::array<double, 3> imu_gyro_{}, imu_accel_{};
  std::array<double, 3> command_min_{}, command_max_{}, command_slew_{};
  std::array<double, Super29Observation::kMaxGoal> command_{};
  std::optional<double> automatic_forward_;
  bool automatic_inplace_{false};
  double rt_accel_seconds_{0.0};  // RT 起步加速时长 [s]，范围 [0.0, 2.0]（<=0 表示无斜坡瞬时阶跃）
  std::size_t goal_dim_{3};
  std::size_t input_size_{Super29Observation::kHistorySize + 3};
  bool supports_inplace_{false};
  Super29Observation history_;
  Super29Observation::Input input_{};
  my_ros2_proto::msg::JointCommand previous_, output_;

  // The session must be destroyed before its environment.
  std::unique_ptr<Ort::Env> ort_env_;
  std::unique_ptr<Ort::Session> session_;
  int decimation_;
  int tick_{}, handover_tick_{}, handover_steps_{}, lumbar_limit_ticks_{};
  double handover_seconds_{}, max_tilt_rad_{};
  std::chrono::milliseconds command_timeout_{}, feedback_timeout_{};
  bool torso_imu_{}, use_gravity_filter_{}, started_{}, has_previous_{}, logged_imu_check_{};
  Fault fault_{Fault::None};

  struct InferenceRequest {
    std::uint64_t generation;
    Super29Observation::Input input;
    std::optional<Super29DiagnosticFrame> diagnostic;
    std::shared_ptr<const my_ros2_proto::msg::JointCommand> actuator_command;
    std::shared_ptr<const sensor_msgs::msg::JointState> actuator_state;
  };
  struct InferenceResult {
    std::uint64_t generation;
    std::array<float, kJoints> actions{};
    std::array<double, kJoints> target{};
    bool valid{};
  };
  std::uint64_t generation_{};
  Clock::time_point policy_activity_{};
  std::mutex inference_mutex_;
  std::condition_variable_any inference_ready_;
  std::optional<InferenceRequest> pending_inference_;
  std::optional<InferenceResult> completed_inference_;
  std::unique_ptr<Super29Diagnostics> diagnostics_;
  std::mutex actuator_mutex_;
  std::shared_ptr<const my_ros2_proto::msg::JointCommand> actuator_command_;
  std::shared_ptr<const sensor_msgs::msg::JointState> actuator_state_;
  Clock::time_point actuator_command_received_{}, actuator_state_received_{};
  Clock::time_point diagnostics_started_{};
  std::int64_t diagnostics_start_ns_{};
  std::uint64_t diagnostics_requested_frames_{};
  // Destroy and join the worker before releasing its session and shared state.
  std::jthread inference_worker_;
};

}  // namespace xyber_x1_infer::rl_control_module
