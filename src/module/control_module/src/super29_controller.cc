#include "control_module/super29_controller.h"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <limits>
#include <set>
#include <stdexcept>
#include <utility>

#include <eigen3/Eigen/Geometry>

#include "control_module/global.h"
#include "control_module/super29_rt_walk.h"

namespace xyber_x1_infer::rl_control_module {
namespace {

template <std::size_t N>
std::array<double, N> ReadArray(const YAML::Node& node, const char* name) {
  const auto values = node[name].as<std::vector<double>>();
  if (values.size() != N ||
      !std::all_of(values.begin(), values.end(), [](double x) { return std::isfinite(x); })) {
    throw std::runtime_error(std::string("super_29: invalid ") + name);
  }
  std::array<double, N> result;
  std::copy(values.begin(), values.end(), result.begin());
  return result;
}

double MoveTowards(double current, double target, double max_step) {
  return current + std::clamp(target - current, -max_step, max_step);
}

std::int64_t UnixTimeNs() {
  return std::chrono::duration_cast<std::chrono::nanoseconds>(
      std::chrono::system_clock::now().time_since_epoch()).count();
}

template <class Message>
void ReadActuatorEffort(const std::shared_ptr<const Message>& message,
                        Super29DiagnosticFrame::ActuatorValues& effort) {
  effort.fill(std::numeric_limits<double>::quiet_NaN());
  if (!message || message->effort.size() != message->name.size()) {
    return;
  }
  for (std::size_t i = 0; i < effort.size(); ++i) {
    const auto name = Super29DiagnosticFrame::kActuatorNames[i];
    const auto found = std::find(message->name.begin(), message->name.end(), name);
    if (found != message->name.end()) {
      effort[i] = message->effort[found - message->name.begin()];
    }
  }
}

}  // namespace

Super29Controller::Super29Controller(bool use_sim_handles, int control_frequency)
    : ControllerBase(use_sim_handles), decimation_(control_frequency / kPolicyHz),
      control_dt_(1.0 / static_cast<double>(control_frequency)) {
  if (control_frequency < kPolicyHz || control_frequency % kPolicyHz != 0) {
    throw std::runtime_error("super_29: control frequency must be a positive multiple of 50 Hz");
  }
}

void Super29Controller::Init(const YAML::Node& cfg) {
  // 支持通过 active_model + models 映射一行切换策略版本（如 "4.1r" / "4.2"），
  // 未配置 active_model 时向后兼容旧版 params_file + onnx_conf.policy_file。
  std::string active_model = "default";
  std::string params_path;
  std::string policy_path;
  if (const auto active = cfg["active_model"]) {
    active_model = active.as<std::string>();
    const auto models = cfg["models"];
    if (active_model.empty() || !models || !models.IsMap() || !models[active_model]) {
      throw std::runtime_error("super_29: unknown active_model '" + active_model + "'");
    }
    const auto selected = models[active_model];
    params_path = selected["params_file"].as<std::string>();
    policy_path = selected["policy_file"].as<std::string>();
  } else {
    params_path = cfg["params_file"].as<std::string>();
    policy_path = cfg["onnx_conf"]["policy_file"].as<std::string>();
  }
  if (params_path.empty() || policy_path.empty()) {
    throw std::runtime_error("super_29: empty params_file or policy_file");
  }
  const auto params = YAML::LoadFile(params_path);
  std::string onnx_sha_short = "unknown";
  if (const auto sha = params["onnx_sha256"]) {
    const auto full = sha.as<std::string>();
    onnx_sha_short = full.substr(0, std::min<std::size_t>(8, full.size()));
  }
  const auto joints = params["joints"];
  if (!joints.IsSequence() || joints.size() != kJoints) {
    throw std::runtime_error("super_29: expected exactly 29 policy joints");
  }
  std::set<std::string> names;
  for (std::size_t i = 0; i < kJoints; ++i) {
    const auto entry = joints[i];
    const auto name = entry["name"].as<std::string>();
    const Joint joint{entry["q0"].as<double>(), entry["action_scale"].as<double>(),
                      entry["kp"].as<double>(), entry["kd"].as<double>(),
                      entry["effort_limit"].as<double>(), entry["min_position"].as<double>(),
                      entry["max_position"].as<double>(), entry["joint_pd_torque"].as<bool>()};
    const std::array numbers{joint.q0, joint.scale, joint.kp, joint.kd, joint.effort,
                             joint.lower, joint.upper};
    if (name.empty() || !names.insert(name).second ||
        !std::all_of(numbers.begin(), numbers.end(), [](double x) { return std::isfinite(x); }) ||
        joint.scale <= 0.0 || joint.kp <= 0.0 || joint.kd < 0.0 || joint.effort <= 0.0 ||
        joint.lower > joint.q0 || joint.upper < joint.q0) {
      throw std::runtime_error("super_29: invalid joint parameters for " + name);
    }
    joint_names_.push_back(name);
    joints_[i] = joint;
  }
  const std::array lumbar_names{"lumbar_yaw_joint", "lumbar_roll_joint", "lumbar_pitch_joint"};
  for (std::size_t i = 0; i < lumbar_.size(); ++i) {
    const auto it = std::find(joint_names_.begin(), joint_names_.end(), lumbar_names[i]);
    if (it == joint_names_.end()) {
      throw std::runtime_error("super_29: missing lumbar joint");
    }
    lumbar_[i] = it - joint_names_.begin();
  }
  // 定位左右并联脚踝关节索引，供目标耦合包络与 1 kHz 边界软墙保护使用。
  const auto find_joint = [this](const char* target_name) -> std::size_t {
    const auto it = std::find(joint_names_.begin(), joint_names_.end(), target_name);
    if (it == joint_names_.end()) {
      throw std::runtime_error(std::string("super_29: missing joint ") + target_name);
    }
    return static_cast<std::size_t>(it - joint_names_.begin());
  };
  left_ankle_ = {find_joint("left_ankle_pitch_joint"), find_joint("left_ankle_roll_joint")};
  right_ankle_ = {find_joint("right_ankle_pitch_joint"), find_joint("right_ankle_roll_joint")};
  for (const auto idx : {left_ankle_[0], left_ankle_[1], right_ankle_[0], right_ankle_[1]}) {
    if (!joints_[idx].torque) {
      throw std::runtime_error("super_29: ankle joints must use joint_pd_torque");
    }
  }
  for (auto* values : {&joint_state_data_.position, &joint_state_data_.velocity,
                       &joint_state_data_.effort, &output_.position, &output_.velocity,
                       &output_.effort, &output_.stiffness, &output_.damping}) {
    values->resize(kJoints);
  }
  output_.name = joint_names_;
  previous_ = output_;

  const auto imu = cfg["imu_conf"];
  const auto frame = imu["imu_frame"].as<std::string>();
  if (frame != "torso" && frame != "pelvis") {
    throw std::runtime_error("super_29: imu_frame must be torso or pelvis");
  }
  torso_imu_ = frame == "torso";
  gyro_bias_ = ReadArray<3>(imu, "gyro_bias");
  max_tilt_rad_ = imu["max_tilt_rad"].as<double>();
  // 解析重力投影来源：真机默认使用上位机门控 accel+gyro 滤波，仿真可使用 quat。
  const std::string gravity_source =
      imu["gravity_source"] ? imu["gravity_source"].as<std::string>() : "quat";
  if (gravity_source != "quat" && gravity_source != "accel_gyro_filter") {
    throw std::runtime_error("super_29: gravity_source must be quat or accel_gyro_filter");
  }
  use_gravity_filter_ = gravity_source == "accel_gyro_filter";
  Super29GravityFilter::Config filter_cfg;
  if (imu["gravity_filter_kp"]) {
    filter_cfg.kp = imu["gravity_filter_kp"].as<double>();
  }
  if (imu["gravity_filter_accel_sigma"]) {
    filter_cfg.accel_sigma = imu["gravity_filter_accel_sigma"].as<double>();
  }
  if (imu["gravity_norm"]) {
    filter_cfg.gravity_norm = imu["gravity_norm"].as<double>();
  }
  if (!std::isfinite(filter_cfg.kp) || filter_cfg.kp < 0.0 ||
      !std::isfinite(filter_cfg.accel_sigma) || filter_cfg.accel_sigma <= 0.0 ||
      !std::isfinite(filter_cfg.gravity_norm) || filter_cfg.gravity_norm <= 1.0) {
    throw std::runtime_error("super_29: invalid gravity filter configuration");
  }
  gravity_filter_.Configure(filter_cfg);
  gravity_filter_.Reset();

  // 解析并联脚踝安全包络与 1 kHz 边界软墙参数。
  Super29AnkleGuard::Config ankle_cfg;
  if (const auto guard = cfg["ankle_guard_conf"]) {
    if (guard["enabled"]) {
      ankle_cfg.enabled = guard["enabled"].as<bool>();
    }
    if (guard["wall_kp"]) {
      ankle_cfg.wall_kp = guard["wall_kp"].as<double>();
    }
    if (guard["wall_kd"]) {
      ankle_cfg.wall_kd = guard["wall_kd"].as<double>();
    }
  }
  if (!std::isfinite(ankle_cfg.wall_kp) || ankle_cfg.wall_kp < 0.0 ||
      !std::isfinite(ankle_cfg.wall_kd) || ankle_cfg.wall_kd < 0.0) {
    throw std::runtime_error("super_29: invalid ankle_guard_conf");
  }
  ankle_guard_.Configure(ankle_cfg);

  // 解析腰部实测越限急停保护（与 params.yaml 策略目标限幅解耦，留足惯性刹车缓冲带）。
  LumbarGuardConfig lumbar_cfg;
  const int control_hz = decimation_ * kPolicyHz;
  double debounce_ms = 50.0;
  if (const auto lguard = cfg["lumbar_guard_conf"]) {
    if (lguard["roll_limit"]) {
      const auto r = ReadArray<2>(lguard, "roll_limit");
      lumbar_cfg.roll_min = r[0];
      lumbar_cfg.roll_max = r[1];
    }
    if (lguard["pitch_limit"]) {
      const auto p = ReadArray<2>(lguard, "pitch_limit");
      lumbar_cfg.pitch_min = p[0];
      lumbar_cfg.pitch_max = p[1];
    }
    if (lguard["debounce_ms"]) {
      debounce_ms = lguard["debounce_ms"].as<double>();
    }
    if (lguard["return_vel_rad_s"]) {
      lumbar_cfg.return_vel_threshold = lguard["return_vel_rad_s"].as<double>();
    }
  }
  if (!std::isfinite(lumbar_cfg.roll_min) || !std::isfinite(lumbar_cfg.roll_max) ||
      lumbar_cfg.roll_min >= 0.0 || lumbar_cfg.roll_max <= 0.0 ||
      !std::isfinite(lumbar_cfg.pitch_min) || !std::isfinite(lumbar_cfg.pitch_max) ||
      lumbar_cfg.pitch_min >= 0.0 || lumbar_cfg.pitch_max <= 0.0 ||
      !std::isfinite(debounce_ms) || debounce_ms <= 0.0 ||
      !std::isfinite(lumbar_cfg.return_vel_threshold) || lumbar_cfg.return_vel_threshold < 0.0) {
    throw std::runtime_error("super_29: invalid lumbar_guard_conf");
  }
  lumbar_cfg.debounce_ticks =
      std::max(1, static_cast<int>(std::lround(debounce_ms * 1.0e-3 * control_hz)));
  lumbar_guard_ = lumbar_cfg;
  const auto command = cfg["command_conf"];
  command_min_ = ReadArray<3>(command, "min");
  command_max_ = ReadArray<3>(command, "max");
  command_slew_ = ReadArray<3>(command, "slew_per_second");
  for (std::size_t i = 0; i < command_.size(); ++i) {
    if (command_min_[i] > 0.0 || command_max_[i] < 0.0 || command_slew_[i] <= 0.0) {
      throw std::runtime_error("super_29: invalid velocity command bounds");
    }
  }
  command_timeout_ = std::chrono::milliseconds(command["timeout_ms"].as<int>());
  feedback_timeout_ = std::chrono::milliseconds(cfg["feedback_timeout_ms"].as<int>());
  handover_seconds_ = cfg["handover_seconds"].as<double>();
  if (!(max_tilt_rad_ > 0.0 && max_tilt_rad_ < 1.57) ||
      !(handover_seconds_ > 0.0 && handover_seconds_ <= 5.0) ||
      command_timeout_.count() <= 0 || feedback_timeout_.count() <= 0) {
    throw std::runtime_error("super_29: invalid timing or tilt configuration");
  }

  Ort::SessionOptions options;
  options.SetInterOpNumThreads(1);
  options.SetIntraOpNumThreads(1);
  // 禁止 ORT 线程自旋，避免与实时控制核争抢 CPU。
  options.AddConfigEntry("session.intra_op.allow_spinning", "0");
  ort_env_ = std::make_unique<Ort::Env>(ORT_LOGGING_LEVEL_WARNING, "super_29");
  session_ = std::make_unique<Ort::Session>(*ort_env_, policy_path.c_str(), options);
  Ort::AllocatorWithDefaultOptions allocator;
  if (session_->GetInputCount() != 1 || session_->GetOutputCount() != 1 ||
      std::string(session_->GetInputNameAllocated(0, allocator).get()) != "obs" ||
      std::string(session_->GetOutputNameAllocated(0, allocator).get()) != "actions") {
    throw std::runtime_error("super_29: expected a single obs input and actions output");
  }
  const auto input_type = session_->GetInputTypeInfo(0);
  const auto output_type = session_->GetOutputTypeInfo(0);
  const auto input = input_type.GetTensorTypeAndShapeInfo();
  const auto output = output_type.GetTensorTypeAndShapeInfo();
  if (input.GetShape() != std::vector<int64_t>{1, Super29Observation::kInputSize} ||
      output.GetShape() != std::vector<int64_t>{1, kJoints} ||
      input.GetElementType() != ONNX_TENSOR_ELEMENT_DATA_TYPE_FLOAT ||
      output.GetElementType() != ONNX_TENSOR_ELEMENT_DATA_TYPE_FLOAT) {
    throw std::runtime_error("super_29: expected float32 obs[1,468] -> actions[1,29]");
  }
  try {
    // 将 active_model 与 ONNX 短哈希拼入诊断文件名前缀，并清洗文件名非法字符。
    std::string model_tag = active_model + "_" + onnx_sha_short;
    for (char& ch : model_tag) {
      const unsigned char uch = static_cast<unsigned char>(ch);
      if (!(std::isalnum(uch) || ch == '.' || ch == '-' || ch == '_')) {
        ch = '_';
      }
    }
    diagnostics_ = std::make_unique<Super29Diagnostics>(joint_names_, std::move(model_tag));
  } catch (const std::exception& error) {
    AIMRT_ERROR("super_29 cannot start diagnostics: {}", error.what());
  }
  inference_worker_ = std::jthread([this](std::stop_token stop) { InferenceLoop(stop); });
  AIMRT_INFO(
      "Loaded super_29 [model={}, sha={}]: policy={}, 29 joints, five proprio frames, 50 Hz, "
      "IMU frame {}, gravity_source {}, ankle_guard {}, "
      "lumbar_guard(roll=[{:+.3f},{:+.3f}],pitch=[{:+.3f},{:+.3f}],debounce={}ticks)",
      active_model, onnx_sha_short, policy_path, frame, gravity_source,
      ankle_cfg.enabled ? "on" : "off", lumbar_guard_.roll_min, lumbar_guard_.roll_max,
      lumbar_guard_.pitch_min, lumbar_guard_.pitch_max, lumbar_guard_.debounce_ticks);
}

void Super29Controller::SetImuData(const sensor_msgs::msg::Imu imu_data) {
  const auto now = Clock::now();
  std::lock_guard<std::shared_mutex> lock(imu_mutex_);
  imu_data_ = imu_data;
  imu_received_ = now;
  // 在 stand 等前置模式中持续更新门控重力估计器，保证切入 super_29 时零偏置且无跳变。
  const Eigen::Vector3d gyro(imu_data.angular_velocity.x - gyro_bias_[0],
                             imu_data.angular_velocity.y - gyro_bias_[1],
                             imu_data.angular_velocity.z - gyro_bias_[2]);
  const Eigen::Vector3d accel(imu_data.linear_acceleration.x,
                              imu_data.linear_acceleration.y,
                              imu_data.linear_acceleration.z);
  gravity_filter_.Update(gyro, accel, now);
}

void Super29Controller::RestartController() {
  {
    std::lock_guard lock(joy_mutex_);
    command_received_ = {};
  }
  {
    std::lock_guard lock(inference_mutex_);
    pending_inference_.reset();
    completed_inference_.reset();
  }
  history_.Reset();
  command_.fill(0.0);
  automatic_forward_.reset();
  automatic_yaw_hold_ = false;
  yaw_hold_was_active_ = false;
  yaw_error_rad_ = 0.0;
  yaw_rate_world_ = 0.0;
  action_.fill(0.0f);
  tick_ = handover_tick_ = handover_steps_ = lumbar_limit_ticks_ = 0;
  started_ = has_previous_ = logged_imu_check_ = false;
  ++generation_;
  diagnostics_started_ = Clock::now();
  diagnostics_start_ns_ = UnixTimeNs();
  diagnostics_requested_frames_ = 0;
  policy_activity_ = {};
  fault_ = Fault::None;
}

void Super29Controller::SetTransitionStartCommand(
    const my_ros2_proto::msg::JointCommand& previous, int32_t control_frequency) {
  for (std::size_t i = 0; i < kJoints; ++i) {
    const auto found = std::find(previous.name.begin(), previous.name.end(), joint_names_[i]);
    if (found == previous.name.end()) {
      return;
    }
    const std::size_t source = found - previous.name.begin();
    previous_.position[i] = previous.position[source];
    previous_.velocity[i] = previous.velocity[source];
    previous_.effort[i] = previous.effort[source];
    previous_.stiffness[i] = previous.stiffness[source];
    previous_.damping[i] = previous.damping[source];
  }
  handover_steps_ = std::max(1, static_cast<int>(std::lround(control_frequency * handover_seconds_)));
  has_previous_ = true;
}

void Super29Controller::SetActuatorCommand(
    std::shared_ptr<const my_ros2_proto::msg::JointCommand> command) {
  std::lock_guard lock(actuator_mutex_);
  actuator_command_ = std::move(command);
  actuator_command_received_ = Clock::now();
}

void Super29Controller::SetActuatorState(std::shared_ptr<const sensor_msgs::msg::JointState> state) {
  std::lock_guard lock(actuator_mutex_);
  actuator_state_ = std::move(state);
  actuator_state_received_ = Clock::now();
}

bool Super29Controller::ReadFeedback(Clock::time_point now) {
  Eigen::Quaterniond orientation;
  Eigen::Vector3d gyro;
  Eigen::Vector3d filtered_gravity(0.0, 0.0, -1.0);
  bool filtered_valid = false;
  {
    std::shared_lock lock(imu_mutex_);
    if (imu_received_ == Clock::time_point{} || now - imu_received_ > feedback_timeout_) {
      return false;
    }
    const auto& quat = imu_data_.orientation;
    const auto& w = imu_data_.angular_velocity;
    const auto& accel = imu_data_.linear_acceleration;
    imu_quaternion_ = {quat.w, quat.x, quat.y, quat.z};
    imu_gyro_ = {w.x, w.y, w.z};
    imu_accel_ = {accel.x, accel.y, accel.z};
    orientation = Eigen::Quaterniond(quat.w, quat.x, quat.y, quat.z);
    gyro = Eigen::Vector3d(w.x - gyro_bias_[0], w.y - gyro_bias_[1], w.z - gyro_bias_[2]);
    filtered_valid = gravity_filter_.Valid();
    filtered_gravity = gravity_filter_.Gravity();
  }
  const double norm = orientation.norm();
  const bool quat_valid = std::isfinite(norm) && norm >= 0.5;
  if (!gyro.allFinite()) {
    return false;
  }
  if (use_gravity_filter_) {
    if (!filtered_valid || !filtered_gravity.allFinite()) {
      return false;
    }
  } else if (!quat_valid) {
    return false;
  }
  {
    std::shared_lock lock(joint_state_mutex_);
    if (joints_received_ == Clock::time_point{} || now - joints_received_ > feedback_timeout_) {
      return false;
    }
    for (std::size_t i = 0; i < kJoints; ++i) {
      if (!std::isfinite(joint_state_data_.position[i]) || !std::isfinite(joint_state_data_.velocity[i])) {
        return false;
      }
    }
    std::copy_n(joint_state_data_.position.begin(), kJoints, q_.begin());
    std::copy_n(joint_state_data_.velocity.begin(), kJoints, dq_.begin());
    std::copy_n(joint_state_data_.effort.begin(), kJoints, joint_effort_.begin());
  }
  Eigen::Vector3d quat_gravity(0.0, 0.0, -1.0);
  if (quat_valid) {
    orientation.coeffs() /= norm;
    quat_gravity = orientation.conjugate() * Eigen::Vector3d(0.0, 0.0, -1.0);
  }
  Eigen::Vector3d gravity = use_gravity_filter_ ? filtered_gravity : quat_gravity;
  if (!logged_imu_check_) {
    logged_imu_check_ = true;
    constexpr double kRadToDeg = 180.0 / 3.14159265358979323846;
    const double use_pitch = std::atan2(gravity.x(), -gravity.z()) * kRadToDeg;
    const double use_roll = std::atan2(-gravity.y(), -gravity.z()) * kRadToDeg;
    if (quat_valid) {
      const double q_pitch = std::atan2(quat_gravity.x(), -quat_gravity.z()) * kRadToDeg;
      const double q_roll = std::atan2(-quat_gravity.y(), -quat_gravity.z()) * kRadToDeg;
      AIMRT_INFO(
          "super_29 entry IMU ({}): used(pitch={:+.2f}deg, roll={:+.2f}deg) vs "
          "raw_quat(pitch={:+.2f}deg, roll={:+.2f}deg)",
          use_gravity_filter_ ? "accel_gyro_filter" : "quat",
          use_pitch, use_roll, q_pitch, q_roll);
    } else {
      AIMRT_INFO("super_29 entry IMU ({}): used(pitch={:+.2f}deg, roll={:+.2f}deg)",
                 use_gravity_filter_ ? "accel_gyro_filter" : "quat", use_pitch, use_roll);
    }
  }
  if (torso_imu_) {
    // F1 uses +Z yaw, -X roll and +Y pitch, in that order.
    const Eigen::AngleAxisd yaw(q_[lumbar_[0]], Eigen::Vector3d::UnitZ());
    const Eigen::AngleAxisd roll(-q_[lumbar_[1]], Eigen::Vector3d::UnitX());
    const Eigen::AngleAxisd pitch(q_[lumbar_[2]], Eigen::Vector3d::UnitY());
    const Eigen::Quaterniond yaw_roll = yaw * roll;
    const Eigen::Quaterniond torso_to_pelvis = yaw_roll * pitch;
    const Eigen::Vector3d relative = Eigen::Vector3d(0.0, 0.0, dq_[lumbar_[0]]) +
        yaw * Eigen::Vector3d(-dq_[lumbar_[1]], 0.0, 0.0) +
        yaw_roll * Eigen::Vector3d(0.0, dq_[lumbar_[2]], 0.0);
    gravity = torso_to_pelvis * gravity;
    gyro = torso_to_pelvis * gyro - relative;
  }
  for (int i = 0; i < 3; ++i) {
    gravity_[i] = gravity[i];
    angular_velocity_[i] = gyro[i];
  }
  return true;
}

void Super29Controller::Latch(Fault fault, const char* reason) {
  if (fault_ != fault) {
    fault_ = fault;
    AIMRT_ERROR("super_29: {}", reason);
  }
}

void Super29Controller::QueueInference(Clock::time_point now) {
  std::array<double, 3> requested{};
  bool joy_fresh = false;
  bool use_automatic_forward = false;
  {
    std::shared_lock lock(joy_mutex_);
    joy_fresh = command_received_ != Clock::time_point{} &&
                now - command_received_ <= command_timeout_;
    if (handover_tick_ >= handover_steps_) {
      if (automatic_forward_) {
        requested[0] = *automatic_forward_;
        use_automatic_forward = true;
        if (automatic_yaw_hold_) {
          // LT 偏航闭环纠偏：左偏 (yaw_error_rad_ > 0) 时输出负 wz 向右修正，右偏时输出正 wz 向左修正。
          double err = yaw_error_rad_;
          if (std::abs(err) <= yaw_hold_cfg_.deadband_rad) {
            err = 0.0;
          } else {
            err -= std::copysign(yaw_hold_cfg_.deadband_rad, err);
          }
          double wz = -(yaw_hold_cfg_.kp * err + yaw_hold_cfg_.kd * yaw_rate_world_);
          wz = std::clamp(wz, -yaw_hold_cfg_.max_yaw_rate, yaw_hold_cfg_.max_yaw_rate);
          requested[2] = wz;
        }
      } else if (joy_fresh) {
        requested = {joy_data_.linear.x, joy_data_.linear.y, joy_data_.angular.z};
      }
    }
  }
  if (!std::all_of(requested.begin(), requested.end(), [](double x) { return std::isfinite(x); })) {
    requested.fill(0.0);
  }
  for (std::size_t i = 0; i < command_.size(); ++i) {
    // 摇杆控制严格保持 command_conf.min/max 限幅与 slew_per_second 不变；
    // RT 定时行走的 vx 直接按 YAML 的 rt_walk_conf.forward_speed 与 accel_seconds 生效。
    const double lo =
        (use_automatic_forward && i == 0) ? Super29RtWalk::kMinForwardSpeedMps : command_min_[i];
    const double hi =
        (use_automatic_forward && i == 0) ? Super29RtWalk::kMaxForwardSpeedMps : command_max_[i];
    const double target = std::clamp(requested[i], lo, hi);
    if (use_automatic_forward && i == 0 && std::abs(target) > std::abs(command_[0]) &&
        (command_[0] == 0.0 || target * command_[0] >= 0.0)) {
      // RT 起步加速阶段：按 accel_seconds [0.0, 2.0] s 从 0 线性加速到目标速度（0 s 瞬时阶跃）；
      // 减速回零阶段仍走 command_slew_[0] 平滑刹车，防止快起步参数引起急刹前扑。
      if (rt_accel_seconds_ <= 0.0) {
        command_[0] = target;
      } else {
        const double max_step = std::abs(target) / (rt_accel_seconds_ * kPolicyHz);
        command_[0] = MoveTowards(command_[0], target, max_step);
      }
    } else {
      command_[i] = MoveTowards(command_[i], target, command_slew_[i] / kPolicyHz);
    }
  }

  Super29Observation::Frame frame;
  auto out = std::copy(gravity_.begin(), gravity_.end(), frame.begin());
  out = std::copy(angular_velocity_.begin(), angular_velocity_.end(), out);
  for (std::size_t i = 0; i < kJoints; ++i) {
    *out++ = static_cast<float>(q_[i] - joints_[i].q0);
  }
  out = std::copy(dq_.begin(), dq_.end(), out);
  std::copy(action_.begin(), action_.end(), out);
  history_.Push(frame);
  history_.Pack(command_, input_);

  InferenceRequest next{generation_, input_, std::nullopt, nullptr, nullptr};
  const auto elapsed = now - diagnostics_started_;
  if (diagnostics_ && diagnostics_start_ns_ != 0 && elapsed < kDiagnosticsDuration &&
      diagnostics_requested_frames_ < kPolicyHz * kDiagnosticsDuration.count()) {
    auto& diag = next.diagnostic.emplace();
    diag.mode_start_ns = diagnostics_start_ns_;
    diag.timestamp_ns = UnixTimeNs();
    diag.elapsed_s = std::chrono::duration<double>(elapsed).count();
    diag.requested_frame = diagnostics_requested_frames_++;
    diag.joy_fresh = joy_fresh;
    diag.requested = requested;
    std::copy_n(input_.end() - 3, 3, diag.command.begin());
    diag.imu_quaternion = imu_quaternion_;
    diag.imu_gyro = imu_gyro_;
    diag.imu_accel = imu_accel_;
    diag.gravity = gravity_;
    diag.angular_velocity = angular_velocity_;
    diag.position = q_;
    diag.velocity = dq_;
    diag.effort = joint_effort_;
    const auto& last_cmd = !started_ && has_previous_ ? previous_ : output_;
    std::copy_n(last_cmd.position.begin(), kJoints, diag.previous_cmd_position.begin());
    std::copy_n(last_cmd.velocity.begin(), kJoints, diag.previous_cmd_velocity.begin());
    std::copy_n(last_cmd.effort.begin(), kJoints, diag.previous_cmd_effort.begin());
    std::copy_n(last_cmd.stiffness.begin(), kJoints, diag.previous_cmd_kp.begin());
    std::copy_n(last_cmd.damping.begin(), kJoints, diag.previous_cmd_kd.begin());
    diag.actuator_cmd_age_ms = diag.actuator_state_age_ms = std::numeric_limits<double>::quiet_NaN();
    std::unique_lock actuator_lock(actuator_mutex_, std::try_to_lock);
    if (actuator_lock) {
      const auto now_actuator = Clock::now();
      if (actuator_command_ && now_actuator - actuator_command_received_ <= feedback_timeout_) {
        next.actuator_command = actuator_command_;
        diag.actuator_cmd_age_ms =
            std::chrono::duration<double, std::milli>(now_actuator - actuator_command_received_).count();
      }
      if (actuator_state_ && now_actuator - actuator_state_received_ <= feedback_timeout_) {
        next.actuator_state = actuator_state_;
        diag.actuator_state_age_ms =
            std::chrono::duration<double, std::milli>(now_actuator - actuator_state_received_).count();
      }
    }
  }

  {
    std::unique_lock lock(inference_mutex_, std::try_to_lock);
    if (!lock) {
      return;
    }
    pending_inference_ = std::move(next);
  }
  if (policy_activity_ == Clock::time_point{}) {
    policy_activity_ = now;
  }
  inference_ready_.notify_one();
}

void Super29Controller::InferenceLoop(std::stop_token stop) {
  const auto memory = Ort::MemoryInfo::CreateCpu(OrtArenaAllocator, OrtMemTypeDefault);
  const int64_t input_shape[]{1, Super29Observation::kInputSize};
  const int64_t output_shape[]{1, kJoints};
  const char* input_name = "obs";
  const char* output_name = "actions";
  while (!stop.stop_requested()) {
    std::unique_lock lock(inference_mutex_);
    if (!inference_ready_.wait(lock, stop, [this] { return pending_inference_.has_value(); })) {
      return;
    }
    auto request = std::move(*pending_inference_);
    pending_inference_.reset();
    lock.unlock();

    InferenceResult result{request.generation};
    Clock::time_point inference_start{};
    try {
      auto input = Ort::Value::CreateTensor<float>(memory, request.input.data(),
                                                   request.input.size(), input_shape, 2);
      auto output = Ort::Value::CreateTensor<float>(memory, result.actions.data(),
                                                    result.actions.size(), output_shape, 2);
      inference_start = Clock::now();
      session_->Run(Ort::RunOptions{nullptr}, &input_name, &input, 1, &output_name, &output, 1);
      result.valid = std::all_of(result.actions.begin(), result.actions.end(),
                                 [](float action) { return std::isfinite(action); });
    } catch (const std::exception& error) {
      AIMRT_ERROR("super_29 ONNX inference: {}", error.what());
    }
    const auto inference_end = Clock::now();
    std::array<double, kJoints> raw_targets{};
    if (result.valid) {
      for (std::size_t i = 0; i < kJoints; ++i) {
        const auto& joint = joints_[i];
        raw_targets[i] = joint.q0 + joint.scale * result.actions[i];
        result.target[i] = std::clamp(raw_targets[i], joint.lower, joint.upper);
      }
      // 施加脚踝宽松目标限幅（物理奇异/越表保护由 1 kHz 实测耦合软墙负责）。
      ankle_guard_.ClampTarget(result.target[left_ankle_[0]], result.target[left_ankle_[1]]);
      ankle_guard_.ClampTarget(result.target[right_ankle_[0]], result.target[right_ankle_[1]]);
    }
    {
      std::lock_guard result_lock(inference_mutex_);
      completed_inference_ = result;
    }
    if (request.diagnostic && inference_start != Clock::time_point{}) {
      auto& diag = *request.diagnostic;
      diag.input = request.input;
      diag.inference_ms = std::chrono::duration<double, std::milli>(inference_end - inference_start).count();
      diag.inference_valid = result.valid;
      diag.actions = result.actions;
      if (result.valid) {
        diag.target_raw = raw_targets;
        diag.target_limited = result.target;
      } else {
        diag.target_raw.fill(std::numeric_limits<double>::quiet_NaN());
        diag.target_limited = diag.target_raw;
      }
      ReadActuatorEffort(request.actuator_command, diag.actuator_cmd_effort);
      ReadActuatorEffort(request.actuator_state, diag.actuator_state_effort);
      diagnostics_->Submit(diag);
    }
  }
}

void Super29Controller::CollectInference(Clock::time_point now) {
  std::optional<InferenceResult> result;
  {
    std::unique_lock lock(inference_mutex_, std::try_to_lock);
    if (lock) {
      result = completed_inference_;
      completed_inference_.reset();
    }
  }
  if (!result || result->generation != generation_) {
    if (policy_activity_ != Clock::time_point{} && now - policy_activity_ > feedback_timeout_) {
      Latch(Fault::PassiveDamping, "policy output timed out");
    }
    return;
  }
  if (!result->valid) {
    Latch(Fault::PassiveDamping, "policy inference failed or returned non-finite actions");
    return;
  }
  action_ = result->actions;
  target_ = result->target;
  policy_activity_ = now;
  started_ = true;
}

void Super29Controller::Update() {
  const auto now = Clock::now();
  if (fault_ == Fault::ZeroEffort) {
    return;
  }
  if (!ReadFeedback(now)) {
    if (started_ || fault_ != Fault::None) {
      Latch(Fault::ZeroEffort, "invalid or stale IMU/joint feedback");
    }
    return;
  }
  // 腰部实测越限急停保护：使用独立外移阈值与延长防抖，且正在向安全区内回拉时不累加误杀计数。
  const auto lumbar_breaching = [this](std::size_t idx, double lo, double hi) {
    if (q_[idx] <= lo) {
      return dq_[idx] < lumbar_guard_.return_vel_threshold;
    }
    if (q_[idx] >= hi) {
      return dq_[idx] > -lumbar_guard_.return_vel_threshold;
    }
    return false;
  };
  const bool lumbar_over =
      lumbar_breaching(lumbar_[1], lumbar_guard_.roll_min, lumbar_guard_.roll_max) ||
      lumbar_breaching(lumbar_[2], lumbar_guard_.pitch_min, lumbar_guard_.pitch_max);
  lumbar_limit_ticks_ = lumbar_over ? lumbar_limit_ticks_ + 1 : 0;
  if (lumbar_limit_ticks_ >= lumbar_guard_.debounce_ticks) {
    Latch(Fault::ZeroEffort, "lumbar safety limit reached");
    return;
  }
  if (-gravity_[2] < std::cos(max_tilt_rad_)) {
    Latch(Fault::PassiveDamping, "tilt limit reached");
    return;
  }
  // LT 直线行走偏航角 1 kHz 积分：将骨盆角速度投影到世界垂直向上轴 (-gravity_)，
  // 消除前倾/侧倾耦合；仅在 Forward 阶段积分，进入 Forward 首拍自动清零锁定起跑朝向。
  if (automatic_yaw_hold_) {
    if (!yaw_hold_was_active_) {
      yaw_error_rad_ = 0.0;
      yaw_hold_was_active_ = true;
    }
    const double g_norm = std::sqrt(gravity_[0] * gravity_[0] + gravity_[1] * gravity_[1] +
                                    gravity_[2] * gravity_[2]);
    double yaw_rate = angular_velocity_[2];
    if (g_norm > 1e-6) {
      yaw_rate = -(gravity_[0] * angular_velocity_[0] + gravity_[1] * angular_velocity_[1] +
                   gravity_[2] * angular_velocity_[2]) /
                 g_norm;
    }
    yaw_rate_world_ = yaw_rate;
    constexpr double kPi = 3.14159265358979323846;
    yaw_error_rad_ = std::clamp(yaw_error_rad_ + yaw_rate * control_dt_, -kPi, kPi);
  } else {
    yaw_hold_was_active_ = false;
    yaw_error_rad_ = 0.0;
    yaw_rate_world_ = 0.0;
  }
  if (fault_ == Fault::None) {
    CollectInference(now);
    if (fault_ == Fault::None && tick_ == 0) {
      QueueInference(now);
    }
  }
  tick_ = (tick_ + 1) % decimation_;
}

my_ros2_proto::msg::JointCommand Super29Controller::GetJointCmdData() {
  if (!started_ && fault_ == Fault::None && has_previous_) {
    return previous_;
  }
  double blend = 1.0;
  if (started_ && fault_ == Fault::None && has_previous_ && handover_tick_ < handover_steps_) {
    blend = static_cast<double>(++handover_tick_) / handover_steps_;
  }
  // 1 kHz 并联脚踝边界软墙（在正常限幅与 200 ms 交接前合成）。
  std::array<double, kJoints> ankle_wall_effort{};
  if (fault_ == Fault::None && started_ && ankle_guard_.Enabled()) {
    const auto [lp_tau, lr_tau] = ankle_guard_.SoftWallTorque(
        q_[left_ankle_[0]], dq_[left_ankle_[0]], q_[left_ankle_[1]], dq_[left_ankle_[1]]);
    const auto [rp_tau, rr_tau] = ankle_guard_.SoftWallTorque(
        q_[right_ankle_[0]], dq_[right_ankle_[0]], q_[right_ankle_[1]], dq_[right_ankle_[1]]);
    ankle_wall_effort[left_ankle_[0]] = lp_tau;
    ankle_wall_effort[left_ankle_[1]] = lr_tau;
    ankle_wall_effort[right_ankle_[0]] = rp_tau;
    ankle_wall_effort[right_ankle_[1]] = rr_tau;
  }
  for (std::size_t i = 0; i < kJoints; ++i) {
    const auto& joint = joints_[i];
    output_.position[i] = joint.q0;
    output_.velocity[i] = output_.effort[i] = output_.stiffness[i] = output_.damping[i] = 0.0;
    if (fault_ == Fault::PassiveDamping) {
      if (joint.torque) {
        output_.effort[i] = std::clamp(-joint.kd * dq_[i], -joint.effort, joint.effort);
      } else {
        output_.damping[i] = joint.kd;
      }
    } else if (fault_ == Fault::None && started_) {
      if (joint.torque) {
        output_.effort[i] = std::clamp(
            joint.kp * (target_[i] - q_[i]) - joint.kd * dq_[i] + ankle_wall_effort[i],
            -joint.effort, joint.effort);
      } else {
        output_.position[i] = target_[i];
        output_.stiffness[i] = joint.kp;
        output_.damping[i] = joint.kd;
      }
      if (blend < 1.0) {
        output_.position[i] = joint.torque ? previous_.position[i]
                                           : std::lerp(previous_.position[i], output_.position[i], blend);
        output_.velocity[i] = std::lerp(previous_.velocity[i], output_.velocity[i], blend);
        output_.effort[i] = std::lerp(previous_.effort[i], output_.effort[i], blend);
        output_.stiffness[i] = std::lerp(previous_.stiffness[i], output_.stiffness[i], blend);
        output_.damping[i] = std::lerp(previous_.damping[i], output_.damping[i], blend);
      }
    }
  }
  return output_;
}

}  // namespace xyber_x1_infer::rl_control_module
