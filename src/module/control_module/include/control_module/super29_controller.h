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
  void SetAutomaticYawHold(bool enabled) { automatic_yaw_hold_ = enabled; }
  void SetYawHoldParams(double kp, double kd, double deadband_deg, double max_yaw_rate) {
    constexpr double kDegToRad = 3.14159265358979323846 / 180.0;
    yaw_hold_cfg_.kp = kp;
    yaw_hold_cfg_.kd = kd;
    yaw_hold_cfg_.deadband_rad = deadband_deg * kDegToRad;
    yaw_hold_cfg_.max_yaw_rate = max_yaw_rate;
  }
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
  struct YawHoldInternalConfig {
    double kp{1.5};
    double kd{0.10};
    double deadband_rad{1.0 * 3.14159265358979323846 / 180.0};
    double max_yaw_rate{0.45};
  };
  std::array<double, 3> command_{}, command_min_{}, command_max_{}, command_slew_{};
  std::optional<double> automatic_forward_;
  double rt_accel_seconds_{0.0};  // RT/LT 起步加速时长 [s]，范围 [0.0, 2.0]（<=0 表示无斜坡瞬时阶跃）
  YawHoldInternalConfig yaw_hold_cfg_{};
  bool automatic_yaw_hold_{false};   // LT Forward 阶段开启偏航纠偏标志
  bool yaw_hold_was_active_{false};  // 用于在进入 Forward 首拍清零相对偏航角
  double yaw_error_rad_{0.0};        // 相对起跑朝向的累计世界 Z 轴偏航角 [rad]（左偏为正）
  double yaw_rate_world_{0.0};       // 当前世界垂直轴偏航角速度 [rad/s]
  Super29Observation history_;
  Super29Observation::Input input_{};
  my_ros2_proto::msg::JointCommand previous_, output_;

  // The session must be destroyed before its environment.
  std::unique_ptr<Ort::Env> ort_env_;
  std::unique_ptr<Ort::Session> session_;
  int decimation_;
  double control_dt_{0.001};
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
