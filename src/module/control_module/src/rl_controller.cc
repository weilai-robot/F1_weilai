#include "control_module/rl_controller.h"
#include "dcu_driver_module/ankle_transmission.h"
#include <string.h>
#include <iostream>
#include <cmath>
#include <algorithm>
#include <unordered_map>
#include <chrono>
#include <cstdint>
#include <cstdlib>
#include <ctime>
#include <filesystem>
#include <limits>
#include <sstream>
#include <stdexcept>
#include <string_view>

namespace xyber_x1_infer::rl_control_module {

namespace {

constexpr size_t kDiagRingCapacity = 256;
constexpr size_t kTmRingCapacity = 512;
constexpr auto kLogWorkerPollInterval = std::chrono::milliseconds(1);
constexpr auto kLogFlushInterval = std::chrono::milliseconds(200);

bool IsLegActuator(const std::string& name) {
  return name.find("_hip_") != std::string::npos ||
         name.find("_knee_") != std::string::npos ||
         name.find("_ankle_") != std::string::npos;
}

// 踝并联电机：软件下发 effort；髋/膝串联：下发位置，目标力矩记 0
bool IsParallelLegActuator(const std::string& name) {
  return name.find("_ankle_") != std::string::npos;
}

std::string MakeTimestampString() {
  auto now = std::chrono::system_clock::now();
  auto time_t_now = std::chrono::system_clock::to_time_t(now);
  std::tm tm_now{};
#ifdef _WIN32
  localtime_s(&tm_now, &time_t_now);
#else
  localtime_r(&time_t_now, &tm_now);
#endif
  char time_buf[64];
  std::strftime(time_buf, sizeof(time_buf), "%Y%m%d_%H%M%S", &tm_now);
  return time_buf;
}

}  // namespace

RLController::RLController(bool use_sim_handles, int control_frequency)
    : ControllerBase(use_sim_handles),
      memory_info_(Ort::MemoryInfo::CreateCpu(OrtArenaAllocator, OrtMemTypeDefault)),
      control_frequency_(control_frequency) {
}

RLController::~RLController() {
  StopLoggingWorker();
}

void RLController::Init(const YAML::Node& cfg_node) {
  // 初始化 joint_names_
  joint_names_.clear();
  joint_names_ = cfg_node["joint_list"].as<std::vector<std::string>>();
  // printf("joint_names_: ");
  // for (const auto &name : joint_names_) {
  //   printf("%s ", name.c_str());
  // }
  // printf("\n");
  joint_state_data_.name = joint_names_;
  joint_state_data_.position.resize(joint_names_.size(), 0.0);
  joint_state_data_.velocity.resize(joint_names_.size(), 0.0);
  joint_state_data_.effort.resize(joint_names_.size(), 0.0);

  // 初始化 joint_conf_
  joint_conf_.init_state = Eigen::Map<vector_t>(cfg_node["init_state"].as<std::vector<double>>().data(), cfg_node["init_state"].as<std::vector<double>>().size());
  joint_conf_.stiffness = Eigen::Map<vector_t>(cfg_node["stiffness"].as<std::vector<double>>().data(), cfg_node["stiffness"].as<std::vector<double>>().size());
  joint_conf_.damping = Eigen::Map<vector_t>(cfg_node["damping"].as<std::vector<double>>().data(), cfg_node["damping"].as<std::vector<double>>().size());
  // std::cout << "init_state: " << joint_conf_.init_state.transpose() << std::endl;
  // std::cout << "stiffness: " << joint_conf_.stiffness.transpose() << std::endl;
  // std::cout << "damping: " << joint_conf_.damping.transpose() << std::endl;

  // 其他 RL 参数
  // clang-format off
  walk_step_conf_.action_scale  = cfg_node["walk_step_conf"]["action_scale"].as<double>();
  walk_step_conf_.decimation    = cfg_node["walk_step_conf"]["decimation"].as<int32_t>();
  walk_step_conf_.history_stride = cfg_node["walk_step_conf"]["history_stride"]
                                       ? cfg_node["walk_step_conf"]["history_stride"].as<int32_t>()
                                       : 1;  // 旧配置/50Hz: 每拍入网
  if (walk_step_conf_.history_stride < 1) {
    throw std::invalid_argument("history_stride must be >= 1");
  }
  walk_step_conf_.cycle_time    = cfg_node["walk_step_conf"]["cycle_time"].as<double>();
  walk_step_conf_.sw_mode       = cfg_node["walk_step_conf"]["sw_mode"].as<bool>();
  walk_step_conf_.cmd_threshold = cfg_node["walk_step_conf"]["cmd_threshold"].as<double>();
  walk_step_conf_.cmd_timeout_s = cfg_node["walk_step_conf"]["cmd_timeout_s"].as<double>(0.0);
  if (!std::isfinite(walk_step_conf_.cmd_timeout_s) || walk_step_conf_.cmd_timeout_s < 0.0) {
    throw std::invalid_argument("cmd_timeout_s must be finite and nonnegative");
  }
  // r31 显式开关：缺省 false，旧策略(如 rl_walk_leg_shoulder)保持原相位/历史逻辑
  r31_mode_ = cfg_node["walk_step_conf"]["r31_mode"]
                  ? cfg_node["walk_step_conf"]["r31_mode"].as<bool>()
                  : false;
  obs_scales_.lin_vel           = cfg_node["obs_scales"]["lin_vel"].as<double>();
  obs_scales_.ang_vel           = cfg_node["obs_scales"]["ang_vel"].as<double>();
  obs_scales_.dof_pos           = cfg_node["obs_scales"]["dof_pos"].as<double>();
  obs_scales_.dof_vel           = cfg_node["obs_scales"]["dof_vel"].as<double>();
  obs_scales_.quat              = cfg_node["obs_scales"]["quat"].as<double>();
  onnx_conf_.policy_file        = cfg_node["policy_file"]
                                    ? cfg_node["policy_file"].as<std::string>()
                                    : cfg_node["onnx_conf"]["policy_file"].as<std::string>();
  onnx_conf_.actions_size       = cfg_node["onnx_conf"]["actions_size"].as<int32_t>();
  onnx_conf_.observations_size  = cfg_node["onnx_conf"]["observations_size"].as<int32_t>();
  onnx_conf_.num_hist           = cfg_node["onnx_conf"]["num_hist"].as<int32_t>();
  onnx_conf_.observations_clip  = cfg_node["onnx_conf"]["observations_clip"].as<double>();
  onnx_conf_.actions_clip       = cfg_node["onnx_conf"]["actions_clip"].as<double>();
  // 线程数带默认值 1：兼容旧配置，且默认即单线程串行（避免 ORT 默认吃满全部核）
  onnx_conf_.inter_op_threads = cfg_node["onnx_conf"]["inter_op_threads"]
                                    ? cfg_node["onnx_conf"]["inter_op_threads"].as<int32_t>()
                                    : 1;
  onnx_conf_.intra_op_threads = cfg_node["onnx_conf"]["intra_op_threads"]
                                    ? cfg_node["onnx_conf"]["intra_op_threads"].as<int32_t>()
                                    : 1;
  lpf_conf_.wc                  = cfg_node["lpf_conf"]["wc"].as<double>();
  lpf_conf_.ts                  = cfg_node["lpf_conf"]["ts"].as<double>();
  lpf_conf_.enabled             = cfg_node["lpf_conf"]["enabled"]
                                      ? cfg_node["lpf_conf"]["enabled"].as<bool>()
                                      : true;  // 旧配置无该字段时保持开机行为
  // 两路独立开关：未显式配置时继承 enabled（旧配置等同原行为）
  lpf_conf_.serial_enabled      = cfg_node["lpf_conf"]["serial_enabled"]
                                      ? cfg_node["lpf_conf"]["serial_enabled"].as<bool>()
                                      : lpf_conf_.enabled;
  lpf_conf_.ankle_enabled       = cfg_node["lpf_conf"]["ankle_enabled"]
                                      ? cfg_node["lpf_conf"]["ankle_enabled"].as<bool>()
                                      : lpf_conf_.enabled;
  lpf_conf_.ankle_wc            = cfg_node["lpf_conf"]["ankle_wc"]
                                      ? cfg_node["lpf_conf"]["ankle_wc"].as<double>()
                                      : lpf_conf_.wc;
  lpf_conf_.ankle_ts            = cfg_node["lpf_conf"]["ankle_ts"]
                                      ? cfg_node["lpf_conf"]["ankle_ts"].as<double>()
                                      : lpf_conf_.ts;
  auto paralle_list = cfg_node["lpf_conf"]["paralle_list"].as<std::vector<std::string>>();
  lpf_conf_.paralle_list        = std::set<std::string>(paralle_list.begin(), paralle_list.end());
  // r31 交接过渡：缺省/0 关闭；>0 时按该时长线性过渡
  transition_conf_.duration_s   = (cfg_node["transition_conf"] && cfg_node["transition_conf"]["duration_s"])
                                      ? cfg_node["transition_conf"]["duration_s"].as<double>()
                                      : 0.0;
  model_label_ = cfg_node["model_label"] ? cfg_node["model_label"].as<std::string>() : std::string();
  const auto ankle_limit = cfg_node["ankle_target_limit"];
  bool enable_ankle_target_limit = false;
  if (ankle_limit) {
    if (const auto enabled = ankle_limit["enabled"]; enabled) {
      enable_ankle_target_limit = enabled.as<bool>();
    } else if (const auto labels = ankle_limit["model_labels"]; labels) {
      const auto enabled_models = labels.as<std::vector<std::string>>();
      enable_ankle_target_limit =
          std::find(enabled_models.begin(), enabled_models.end(), model_label_) != enabled_models.end();
    } else if (const auto label = ankle_limit["model_label"]; label) {
      enable_ankle_target_limit = model_label_ == label.as<std::string>();
    }
    std::cerr << "[ankle_target_limit] model=" << model_label_
              << " enabled=" << enable_ankle_target_limit << std::endl;
  }
  if (enable_ankle_target_limit) {
    if (joint_names_.size() != static_cast<std::size_t>(onnx_conf_.actions_size) ||
        lpf_conf_.paralle_list.size() != 4) {
      throw std::invalid_argument("Ankle target limit requires exactly four parallel ankle joints");
    }
    const std::array<std::array<std::string, 2>, 2> ankle_names{{
        {{"left_ankle_pitch_joint", "left_ankle_roll_joint"}},
        {{"right_ankle_pitch_joint", "right_ankle_roll_joint"}},
    }};
    for (std::size_t side = 0; side < ankle_names.size(); ++side) {
      for (std::size_t axis = 0; axis < ankle_names[side].size(); ++axis) {
        const auto& name = ankle_names[side][axis];
        const auto it = std::find(joint_names_.begin(), joint_names_.end(), name);
        if (it == joint_names_.end() || lpf_conf_.paralle_list.count(name) == 0) {
          throw std::invalid_argument("Missing parallel joint for ankle target limit: " + name);
        }
        ankle_target_indices_[side][axis] = static_cast<int>(it - joint_names_.begin());
      }
    }
    const auto map_file = ankle_limit["map_file"].as<std::string>();
    const double joint_limit = ankle_limit["joint_limit_rad"].as<double>();
    const double margin = ankle_limit["margin_rad"].as<double>();
    ankle_target_limiter_ = std::make_unique<dcu_driver_module::AnkleTargetLimiter>(map_file, joint_limit, margin);
    limited_ankle_targets_.resize(joint_names_.size());
    std::cerr << "[ankle_target_limit] model=" << model_label_ << " margin_rad=" << margin
              << " joint_limit_rad=" << joint_limit << " map=" << map_file << std::endl;
  }
  if (!r31_mode_ && walk_step_conf_.history_stride != 1) {
    throw std::invalid_argument("history_stride > 1 requires r31_mode (zero-prefix history)");
  }
  LoadModel();
  // clang-format on
  std::cerr << "[rl_model] label=" << (model_label_.empty() ? "-" : model_label_)
            << " file=" << onnx_conf_.policy_file;
  for (size_t ii = 0; ii < input_shapes_.size(); ++ii) {
    std::cerr << " input" << ii << "=[";
    for (size_t jj = 0; jj < input_shapes_[ii].size(); ++jj) {
      if (jj) std::cerr << ",";
      std::cerr << input_shapes_[ii][jj];
    }
    std::cerr << "]";
  }
  for (size_t ii = 0; ii < output_shapes_.size(); ++ii) {
    std::cerr << " output" << ii << "=[";
    for (size_t jj = 0; jj < output_shapes_[ii].size(); ++jj) {
      if (jj) std::cerr << ",";
      std::cerr << output_shapes_[ii][jj];
    }
    std::cerr << "]";
  }
  std::cerr << " decimation=" << walk_step_conf_.decimation
            << " history_stride=" << walk_step_conf_.history_stride
            << " num_hist=" << onnx_conf_.num_hist
            << " frame_spacing_ms=" << 1000.0 * walk_step_conf_.decimation * 0.001 * walk_step_conf_.history_stride
            << " window_ms=" << 1000.0 * (onnx_conf_.num_hist - 1) * walk_step_conf_.decimation * 0.001 * walk_step_conf_.history_stride
            << std::endl;
  actions_.resize(onnx_conf_.actions_size);
  observations_.resize(onnx_conf_.observations_size * onnx_conf_.num_hist);
  last_actions_.resize(onnx_conf_.actions_size);
  last_actions_.setZero();
  history_len_ = (onnx_conf_.num_hist - 1) * walk_step_conf_.history_stride + 1;
  propri_history_buffer_.resize(onnx_conf_.observations_size * history_len_);
  propri_history_buffer_.setZero();
  loop_count_ = 0;
  low_pass_filters_.clear();
  ankle_low_pass_filters_.clear();
  for (size_t i = 0; i < onnx_conf_.actions_size; ++i) {
    low_pass_filters_.emplace_back(lpf_conf_.wc, lpf_conf_.ts);
    ankle_low_pass_filters_.emplace_back(lpf_conf_.ankle_wc, lpf_conf_.ankle_ts);
  }
  propri_.joint_pos.resize(onnx_conf_.actions_size);
  propri_.joint_vel.resize(onnx_conf_.actions_size);
  propri_.joint_effort.resize(onnx_conf_.actions_size);

  // ---- walk_diag CSV 初始化（进入 r31 行走触发、后台线程写盘）----
  diag_log_dir_ = "test_logs/data_csv";
  std::filesystem::create_directories(diag_log_dir_);
  const auto walk_step = cfg_node["walk_step_conf"];
  diag_record_every_control_tick_ = walk_step["diag_record_every_control_tick"].as<bool>(false);
  const int sample_frequency = diag_record_every_control_tick_ ? control_frequency_
      : control_frequency_ / walk_step_conf_.decimation;
  diag_log_max_count_ = static_cast<int>(walk_step["diag_max_duration_s"].as<double>(600.0) *
                                         sample_frequency);
  if (cfg_node["walk_step_conf"]["diag_mode"])
    diag_mode_label_ = cfg_node["walk_step_conf"]["diag_mode"].as<std::string>();
  else if (!model_label_.empty())
    diag_mode_label_ = model_label_;  // 四模型按标签区分 CSV
  else
    diag_mode_label_ = "walk_leg";
  const int A = onnx_conf_.actions_size;
  pd_pos_des_raw_.assign(A, std::numeric_limits<double>::quiet_NaN());
  pd_pos_des_lpf_.assign(A, std::numeric_limits<double>::quiet_NaN());
  pd_tau_des_raw_.assign(A, std::numeric_limits<double>::quiet_NaN());
  pd_tau_des_lpf_.assign(A, std::numeric_limits<double>::quiet_NaN());
  pd_is_parallel_.assign(A, 0);
  diag_ring_.resize(kDiagRingCapacity);
  for (auto& frame : diag_ring_) {
    frame.actions.resize(A);
    frame.joint_pos.resize(A);
    frame.joint_vel.resize(A);
    frame.joint_effort.resize(A);
    frame.pos_des_raw.resize(A);
    frame.pos_des_lpf.resize(A);
    frame.tau_des_raw.resize(A);
    frame.tau_des_lpf.resize(A);
    frame.pub_pos.resize(A);
    frame.pub_kp.resize(A);
    frame.pub_kd.resize(A);
    frame.pub_eff.resize(A);
    frame.is_parallel.resize(A);
  }
  diag_logging_enabled_ = true;
  std::cerr << "[walk_diag] sample_hz=" << sample_frequency << " max_frames=" << diag_log_max_count_
            << " dir=" << diag_log_dir_ << std::endl;

  // ---- ONNX 输入 .bin 初始化（沿用 X1 tm_obs_input 格式；进入行走触发，时长由配置指定）----
  // 不在此提前建目录：DataFileLogger::Open 用 error_code 建父目录，
  // 目录不可写/被同名文件占用时只影响 .bin 记录，不阻断控制模块初始化。
  tm_log_dir_ = "test_logs/data_csv/t_m";
  tm_log_max_count_ = static_cast<int>(walk_step["tm_max_duration_s"].as<double>(10.0) *
                                      sample_frequency);
  tm_logging_enabled_ = true;
  const size_t tm_frame_elems = observations_.size();  // 实际输入长度 num_hist*obs_dim，不写死 3102
  tm_ring_.resize(kTmRingCapacity);
  for (auto& frame : tm_ring_) {
    frame.observations.resize(tm_frame_elems);
  }
  std::cerr << "[tm_obs_input] sample_hz=" << sample_frequency << " max_frames=" << tm_log_max_count_
            << " frame_bytes=" << tm_frame_elems * sizeof(float)
            << " dir=" << tm_log_dir_ << std::endl;
  // 故障注入（仅验收用）：新会话开文件前暂停 .bin 排空，复现开文件前丢帧。
  if (const char *stall_env = std::getenv("F1_TM_TEST_STALL_MS")) {
    char *end = nullptr;
    const long stall_ms = std::strtol(stall_env, &end, 10);
    if (end != stall_env && stall_ms > 0) {
      tm_test_stall_ms_ = std::chrono::milliseconds(stall_ms);
      std::cerr << "[tm_obs_input] test stall enabled: " << stall_ms
                << " ms before first file open per session" << std::endl;
    }
  }
  StartLoggingWorker();
}

void RLController::RestartController() {
  is_first_frame_ = true;
  diag_pending_frame_ = false;
  phase_time_ = 0.0;
  force_infer_ = true;  // 重入首周期先做观测初始化+推理，再用新动作生成命令
  // 交接过渡由随后的 SetTransitionStartCommand 重新开启；此处先清零
  transition_active_ = false;
  transition_cycle_ = 0;
  // 行走重入不沿用上一次速度指令；进入后由 /cmd_vel_limiter 的新消息重新驱动
  SetCmdData(geometry_msgs::msg::Twist{});
}

void RLController::SetTransitionStartCommand(
    const my_ros2_proto::msg::JointCommand &prev_cmd, int32_t freq) {
  if (transition_conf_.duration_s <= 0.0 || freq <= 0) {
    transition_active_ = false;
    return;
  }
  // 按关节名索引上一拍实际下发命令
  std::unordered_map<std::string, int> idx;
  for (int i = 0; i < static_cast<int>(prev_cmd.name.size()); ++i) {
    idx[prev_cmd.name[i]] = i;
  }
  const size_t n = joint_names_.size();
  trans_pos_.assign(n, 0.0);
  trans_kp_.assign(n, 0.0);
  trans_kd_.assign(n, 0.0);
  trans_eff_.assign(n, 0.0);
  for (size_t j = 0; j < n; ++j) {
    auto it = idx.find(joint_names_[j]);
    if (it == idx.end()) continue;
    const int k = it->second;
    // prev_cmd 为控制器坐标（joint_offset 已在 ControlModule 侧还原），
    // 直接作为过渡起点；发布时由 ControlModule 统一加一次偏置。
    trans_pos_[j] = prev_cmd.position[k];
    trans_kp_[j] = prev_cmd.stiffness[k];
    trans_kd_[j] = prev_cmd.damping[k];
    trans_eff_[j] = prev_cmd.effort[k];
  }
  transition_total_cycles_ =
      std::max(1, static_cast<int>(std::lround(transition_conf_.duration_s * static_cast<double>(freq))));
  transition_cycle_ = 0;
  transition_active_ = true;
}

// ===================== walk_diag 后台写盘线程 =====================
void RLController::SetLoggingActive(bool active, const char* end_reason) {
  FinishTmSession(end_reason);
  if (!active) diag_pending_frame_ = false;
  const uint64_t session = active ? ++diag_next_session_ : 0;
  diag_sample_count_ = 0;
  if (session != 0) BeginTmSession(session);
  diag_active_session_.store(session, std::memory_order_release);
}

void RLController::RecordPublishedCommand(
    const my_ros2_proto::msg::JointCommand &cmd,
    const std::unordered_map<std::string, int> &joint_indices,
    JoystickCmdSource joystick_cmd_source) {
  if (!diag_pending_frame_) return;
  diag_pending_frame_ = false;
  const uint64_t session = diag_active_session_.load(std::memory_order_relaxed);
  if (session == 0 && tm_sample_session_ == 0) return;
  const int64_t timestamp_ns = std::chrono::duration_cast<std::chrono::nanoseconds>(
      std::chrono::system_clock::now().time_since_epoch()).count();
  if (session != 0 && diag_logging_enabled_ && diag_log_max_count_ > 0) {
    (void)EnqueueDiagFrame(cmd, joint_indices, joystick_cmd_source, session, timestamp_ns);
    if (++diag_sample_count_ >= diag_log_max_count_) {
      diag_active_session_.store(0, std::memory_order_release);
    }
  }
  // 每次尝试均计入上限；两次推理之间记录上次实际输入。
  if (tm_sample_session_ != 0) {
    (void)EnqueueTmFrame(tm_sample_session_, timestamp_ns);
    if (tm_sample_count_ >= static_cast<uint64_t>(tm_log_max_count_)) {
      FinishTmSession("frame_limit");
    }
  }
}

void RLController::StopLoggingWorker() {
  if (!log_worker_started_.exchange(false, std::memory_order_acq_rel)) return;
  FinishTmSession("worker_stop");
  log_worker_running_.store(false, std::memory_order_release);
  if (log_worker_thread_.joinable()) log_worker_thread_.join();
}

void RLController::StartLoggingWorker() {
  if (log_worker_started_.exchange(true, std::memory_order_acq_rel)) return;
  log_worker_running_.store(true, std::memory_order_release);
  try {
    log_worker_thread_ = std::thread([this]() { LoggingWorkerLoop(); });
  } catch (...) {
    log_worker_running_.store(false, std::memory_order_release);
    log_worker_started_.store(false, std::memory_order_release);
    throw;
  }
}

void RLController::LoggingWorkerLoop() {
  auto last_diag_flush = std::chrono::steady_clock::now();
  auto last_tm_flush = std::chrono::steady_clock::now();
  while (log_worker_running_.load(std::memory_order_acquire)) {
    DrainDiagBuffer();
    const auto now = std::chrono::steady_clock::now();
    // 故障注入窗口内只暂停 .bin 排空，walk_diag 照常写入。
    if (!tm_stall_active_ || now >= tm_stall_until_) {
      tm_stall_active_ = false;
      DrainTmBuffer(true);
    }
    if (diag_logging_triggered_) {
      // 一旦观察到会话结束且旧帧已排空，立即关闭文件。
      const auto active_session = diag_active_session_.load(std::memory_order_acquire);
      if (active_session != diag_file_session_ &&
          diag_read_idx_.load(std::memory_order_relaxed) == diag_write_idx_.load(std::memory_order_acquire)) {
        FinalizeDiagLogging("session_end");
      } else if (now - last_diag_flush >= kLogFlushInterval) {
        if (!diag_logger_.Flush()) {
          FinalizeDiagLogging("flush_error");
        } else {
          last_diag_flush = now;
        }
      }
    }
    if (tm_file_open_ && !tm_file_error_ && now - last_tm_flush >= kLogFlushInterval) {
      if (!tm_logger_.Flush()) tm_file_error_ = "flush_error";
      last_tm_flush = now;
    }
    ReportTmQueueOverflow();
    std::this_thread::sleep_for(kLogWorkerPollInterval);
  }
  DrainDiagBuffer();
  DrainTmBuffer(false);  // 退出排空时跳过故障注入
  FinalizeDiagLogging("worker_stop");
  ReportTmQueueOverflow();
}

void RLController::FinalizeDiagLogging(const char* reason) {
  if (!diag_logging_triggered_) return;
  const bool flush_ok = diag_logger_.Flush();
  const bool close_ok = diag_logger_.Close();
  diag_logging_triggered_ = false;
  diag_file_actuator_names_.clear();
  const std::string_view rv(reason);
  const bool io_error = (rv == "write_error" || rv == "flush_error");
  if (flush_ok && close_ok && !io_error) {
    std::cerr << "[walk_diag] finished reason=" << reason << " frames=" << diag_log_count_
              << " dropped_total=" << diag_dropped_count_.load(std::memory_order_relaxed) << std::endl;
  } else {
    std::cerr << "[walk_diag] INCOMPLETE reason=" << reason << " frames=" << diag_log_count_
              << " dropped_total=" << diag_dropped_count_.load(std::memory_order_relaxed)
              << " flush_ok=" << flush_ok << " close_ok=" << close_ok << std::endl;
  }
}

void RLController::FinalizeTmLogging(const TmSessionEnd& end) {
  const bool flush_ok = tm_file_open_ && tm_logger_.Flush();
  const bool close_ok = tm_file_open_ && tm_logger_.Close();
  const char* error = tm_file_error_;
  if (!error && tm_file_session_ == 0) error = "no_frames";
  if (!error && !flush_ok) error = "flush_error";
  if (!error && !close_ok) error = "close_error";
  const bool complete = !error && end.dropped == 0 && end.attempted == tm_written_;
  std::cerr << "[tm_obs_input] " << (complete ? "finished" : "INCOMPLETE")
            << " file=" << (tm_current_file_.empty() ? "-" : tm_current_file_)
            << " session_id=" << end.session_id
            << " attempted=" << end.attempted
            << " written=" << tm_written_
            << " dropped=" << end.dropped
            << " reason=" << (error ? error : end.reason)
            << " close=" << end.reason
            << " flush_ok=" << flush_ok << " close_ok=" << close_ok << std::endl;

  tm_file_open_ = false;
  tm_written_ = 0;
  tm_file_session_ = 0;
  tm_current_file_.clear();
  tm_file_error_ = nullptr;
}

void RLController::DrainTmBuffer(bool allow_test_stall) {
  for (;;) {
    const size_t frame_read = tm_read_idx_.load(std::memory_order_relaxed);
    // 先读帧发布位置。如果已看到新会话的帧，旧会话的结束记录也必须可见。
    const size_t frame_write = tm_write_idx_.load(std::memory_order_acquire);
    const size_t end_read = tm_end_read_idx_.load(std::memory_order_relaxed);
    if (end_read != tm_end_write_idx_.load(std::memory_order_acquire)) {
      const TmSessionEnd& end = tm_session_ends_[end_read];
      if (tm_frames_drained_ == end.frames_enqueued) {
        FinalizeTmLogging(end);
        tm_end_read_idx_.store((end_read + 1) % tm_session_ends_.size(), std::memory_order_release);
        continue;
      }
    }
    if (frame_read == frame_write) return;

    const TmFrame& frame = tm_ring_[frame_read];
    if (tm_file_session_ == 0) {
      if (allow_test_stall && tm_test_stall_ms_.count() > 0 && tm_stalled_session_ != frame.session_id) {
        tm_stalled_session_ = frame.session_id;
        tm_stall_until_ = std::chrono::steady_clock::now() + tm_test_stall_ms_;
        tm_stall_active_ = true;
        return;
      }
      tm_file_session_ = frame.session_id;
      tm_current_file_ = tm_log_dir_ + "/tm_obs_input_" + MakeTimestampString() +
                         "_" + std::to_string(frame.timestamp_ns) + ".bin";
      tm_file_open_ = tm_logger_.Open(tm_current_file_, true, false);
      if (tm_file_open_) {
        std::cerr << "[tm_obs_input] triggered file=" << tm_current_file_
                  << " session_id=" << tm_file_session_ << std::endl;
      } else {
        tm_file_error_ = "open_failed";
      }
    }

    if (!tm_file_error_) {
      if (tm_logger_.WriteRaw(frame.observations.data(), frame.observations.size() * sizeof(float))) {
        ++tm_written_;
      } else {
        tm_file_error_ = "write_error";
      }
    }
    ++tm_frames_drained_;
    tm_read_idx_.store((frame_read + 1) % tm_ring_.size(), std::memory_order_release);
  }
}

bool RLController::EnqueueTmFrame(uint64_t session_id, int64_t timestamp_ns) {
  ++tm_sample_count_;  // 环满同样占用一个采样拍
  const size_t write_idx = tm_write_idx_.load(std::memory_order_relaxed);
  const size_t next_idx = (write_idx + 1) % tm_ring_.size();
  if (next_idx == tm_read_idx_.load(std::memory_order_acquire)) {
    ++tm_dropped_;
    return false;
  }

  TmFrame& frame = tm_ring_[write_idx];
  frame.session_id = session_id;
  frame.timestamp_ns = timestamp_ns;
  std::copy(observations_.begin(), observations_.end(), frame.observations.begin());
  ++tm_frames_enqueued_;
  tm_write_idx_.store(next_idx, std::memory_order_release);
  return true;
}

void RLController::BeginTmSession(uint64_t session_id) {
  if (!tm_logging_enabled_) return;
  const size_t write = tm_end_write_idx_.load(std::memory_order_relaxed);
  const size_t next = (write + 1) % tm_session_ends_.size();
  if (next == tm_end_read_idx_.load(std::memory_order_acquire)) {
    tm_skipped_sessions_.fetch_add(1, std::memory_order_relaxed);
    return;
  }
  // 唯一的生产者在本会话结束前不会发布其他记录，保留该空位。
  tm_sample_session_ = session_id;
  tm_sample_count_ = 0;
  tm_dropped_ = 0;
}

void RLController::FinishTmSession(const char* reason) {
  if (tm_sample_session_ == 0) return;
  const size_t write = tm_end_write_idx_.load(std::memory_order_relaxed);
  tm_session_ends_[write] = {tm_sample_session_, tm_sample_count_, tm_dropped_, tm_frames_enqueued_, reason};
  tm_end_write_idx_.store((write + 1) % tm_session_ends_.size(), std::memory_order_release);
  tm_sample_session_ = 0;
}

void RLController::ReportTmQueueOverflow() {
  const auto skipped = tm_skipped_sessions_.exchange(0, std::memory_order_relaxed);
  if (skipped != 0) {
    std::cerr << "[tm_obs_input] INCOMPLETE reason=session_queue_full skipped_sessions="
              << skipped << std::endl;
  }
}

bool RLController::EnqueueDiagFrame(
    const my_ros2_proto::msg::JointCommand &cmd,
    const std::unordered_map<std::string, int> &joint_indices,
    JoystickCmdSource joystick_cmd_source, uint64_t session_id, int64_t timestamp_ns) {
  const size_t write_idx = diag_write_idx_.load(std::memory_order_relaxed);
  const size_t next_idx = (write_idx + 1) % diag_ring_.size();
  if (next_idx == diag_read_idx_.load(std::memory_order_acquire)) {
    diag_dropped_count_.fetch_add(1, std::memory_order_relaxed);
    return false;
  }

  DiagFrame& frame = diag_ring_[write_idx];
  frame.session_id = session_id;
  frame.sample_index = diag_sample_count_;
  frame.policy_inference = diag_policy_inference_;
  frame.joystick_cmd_source = joystick_cmd_source;
  frame.timestamp_ns = timestamp_ns;
  frame.phase_sin = obs_phase_sin_;
  frame.phase_cos = obs_phase_cos_;
  frame.cmd_linear_x = obs_cmd_linear_x_;
  frame.cmd_linear_y = obs_cmd_linear_y_;
  frame.cmd_angular_z = obs_cmd_angular_z_;
  frame.base_euler_x = propri_.base_euler_xyz(0);
  frame.base_euler_y = propri_.base_euler_xyz(1);
  frame.base_euler_z = propri_.base_euler_xyz(2);
  frame.base_ang_vel_x = propri_.base_ang_vel(0);
  frame.base_ang_vel_y = propri_.base_ang_vel(1);
  frame.base_ang_vel_z = propri_.base_ang_vel(2);
  frame.clip_count = 0;

  for (int ii = 0; ii < onnx_conf_.actions_size; ++ii) {
    frame.actions[ii] = actions_[ii];
    frame.joint_pos[ii] = propri_.joint_pos(ii);
    frame.joint_vel[ii] = propri_.joint_vel(ii);
    frame.joint_effort[ii] = propri_.joint_effort(ii);
    frame.pos_des_raw[ii] = pd_pos_des_raw_[ii];
    frame.pos_des_lpf[ii] = pd_pos_des_lpf_[ii];
    frame.tau_des_raw[ii] = pd_tau_des_raw_[ii];
    frame.tau_des_lpf[ii] = pd_tau_des_lpf_[ii];
    const int index = joint_indices.at(joint_names_[ii]);
    frame.pub_pos[ii] = cmd.position[index];
    frame.pub_kp[ii] = cmd.stiffness[index];
    frame.pub_kd[ii] = cmd.damping[index];
    frame.pub_eff[ii] = cmd.effort[index];
    frame.is_parallel[ii] = pd_is_parallel_[ii];
    if (std::abs(actions_[ii]) >= onnx_conf_.actions_clip - 1e-6) ++frame.clip_count;
  }

  if (ankle_target_limiter_) {
    for (std::size_t side = 0; side < ankle_target_indices_.size(); ++side) {
      const auto& indices = ankle_target_indices_[side];
      frame.ankle_pd_targets[side] = {limited_ankle_targets_[indices[0]], limited_ankle_targets_[indices[1]]};
    }
  }

  frame.imu_quat_w = propri_.imu_quat.w();
  frame.imu_quat_x = propri_.imu_quat.x();
  frame.imu_quat_y = propri_.imu_quat.y();
  frame.imu_quat_z = propri_.imu_quat.z();
  frame.imu_gyro_x = propri_.base_ang_vel(0);
  frame.imu_gyro_y = propri_.base_ang_vel(1);
  frame.imu_gyro_z = propri_.base_ang_vel(2);
  frame.imu_accel_x = propri_.imu_accel(0);
  frame.imu_accel_y = propri_.imu_accel(1);
  frame.imu_accel_z = propri_.imu_accel(2);

  {
    std::shared_lock<std::shared_mutex> lock(actuator_state_mutex_);
    frame.actuator_names = actuator_names_;
    const size_t n = actuator_names_.size();
    frame.actuator_cmd_effort.assign(n, std::numeric_limits<double>::quiet_NaN());
    frame.actuator_state_effort.assign(n, std::numeric_limits<double>::quiet_NaN());
    for (size_t ii = 0; ii < n; ++ii) {
      if (ii < actuator_cmd_data_.effort.size()) {
        frame.actuator_cmd_effort[ii] = actuator_cmd_data_.effort[ii];
      }
      if (ii < actuator_state_data_.effort.size()) {
        frame.actuator_state_effort[ii] = actuator_state_data_.effort[ii];
      }
    }
  }

  diag_write_idx_.store(next_idx, std::memory_order_release);
  return true;
}

void RLController::DrainDiagBuffer() {
  // 只处理进入函数时已入队的帧，让两种日志轮流写盘。
  const size_t write_idx = diag_write_idx_.load(std::memory_order_acquire);
  while (diag_read_idx_.load(std::memory_order_relaxed) != write_idx) {
    const size_t read_idx = diag_read_idx_.load(std::memory_order_relaxed);
    const DiagFrame& frame = diag_ring_[read_idx];

    if (frame.session_id != diag_file_session_) {
      FinalizeDiagLogging("session_end");
      diag_file_session_ = frame.session_id;
      std::string label = diag_mode_label_;
      for (auto& ch : label) {
        if (!std::isalnum(static_cast<unsigned char>(ch)) && ch != '_') ch = '_';
      }
      if (label.empty()) label = "walk_leg";
      const std::string diag_path = diag_log_dir_ + "/walk_diag_" + label + "_" + MakeTimestampString() +
                                    "_" + std::to_string(frame.timestamp_ns) + ".csv";
      if (!diag_logger_.Open(diag_path, false, true)) {
        std::cerr << "[walk_diag] open failed: " << diag_path << std::endl;
      } else {
        std::ostringstream header;
        header << "timestamp_ns,mode,joystick_cmd_source,phase_sin,phase_cos"
               << ",cmd_linear_x,cmd_linear_y,cmd_angular_z"
               << ",base_euler_x,base_euler_y,base_euler_z"
               << ",base_ang_vel_x,base_ang_vel_y,base_ang_vel_z";
        for (const auto& name : joint_names_) {
          header << ",action_" << name
                 << ",pos_" << name
                 << ",vel_" << name
                 << ",effort_" << name
                 << ",pos_des_raw_" << name
                 << ",pos_des_lpf_" << name
                 << ",tau_des_raw_" << name
                 << ",tau_des_lpf_" << name
                 << ",pub_pos_" << name
                 << ",pub_kp_" << name
                 << ",pub_kd_" << name
                 << ",pub_eff_" << name
                 << ",is_parallel_" << name;
        }
        if (ankle_target_limiter_) {
          for (const auto& indices : ankle_target_indices_) {
            for (const auto index : indices) header << ",pos_des_limited_" << joint_names_[index];
          }
        }
        header << ",clip_count"
               << ",imu_quat_w,imu_quat_x,imu_quat_y,imu_quat_z"
               << ",imu_gyro_x,imu_gyro_y,imu_gyro_z"
               << ",imu_accel_x,imu_accel_y,imu_accel_z";
        {
          std::shared_lock<std::shared_mutex> lock(actuator_state_mutex_);
          diag_file_actuator_names_.clear();
          for (const auto& name : actuator_names_) {
            if (IsLegActuator(name)) {
              diag_file_actuator_names_.push_back(name);
            }
          }
        }
        for (const auto& name : diag_file_actuator_names_) {
          header << ",actuator_cmd_effort_" << name << ",actuator_state_effort_" << name;
        }
        if (diag_record_every_control_tick_) header << ",sample_index,policy_inference";
        if (!diag_logger_.WriteTextLine(header.str())) {
          const bool close_ok = diag_logger_.Close();
          diag_file_actuator_names_.clear();
          std::cerr << "[walk_diag] header write failed: " << diag_path << " close_ok=" << close_ok << std::endl;
        } else {
          diag_logging_triggered_ = true;
          diag_log_count_ = 0;
          std::cerr << "[walk_diag] triggered: " << diag_path << std::endl;
        }
      }
    }

    if (diag_logging_triggered_ && diag_log_count_ < diag_log_max_count_) {
      std::ostringstream row;
      const char* source = "-";
      if (frame.joystick_cmd_source == JoystickCmdSource::kConstant) source = "constant";
      if (frame.joystick_cmd_source == JoystickCmdSource::kGear) source = "gear";
      row << frame.timestamp_ns << "," << diag_mode_label_ << "," << source
          << "," << frame.phase_sin << "," << frame.phase_cos
          << "," << frame.cmd_linear_x << "," << frame.cmd_linear_y << "," << frame.cmd_angular_z
          << "," << frame.base_euler_x << "," << frame.base_euler_y << "," << frame.base_euler_z
          << "," << frame.base_ang_vel_x << "," << frame.base_ang_vel_y << "," << frame.base_ang_vel_z;
      for (int ii = 0; ii < onnx_conf_.actions_size; ++ii) {
        row << "," << frame.actions[ii]
            << "," << frame.joint_pos[ii]
            << "," << frame.joint_vel[ii]
            << "," << frame.joint_effort[ii]
            << "," << frame.pos_des_raw[ii]
            << "," << frame.pos_des_lpf[ii]
            << "," << frame.tau_des_raw[ii]
            << "," << frame.tau_des_lpf[ii]
            << "," << frame.pub_pos[ii]
            << "," << frame.pub_kp[ii]
            << "," << frame.pub_kd[ii]
            << "," << frame.pub_eff[ii]
            << "," << frame.is_parallel[ii];
      }
      if (ankle_target_limiter_) {
        for (const auto& target : frame.ankle_pd_targets) row << "," << target[0] << "," << target[1];
      }
      row << "," << frame.clip_count
          << "," << frame.imu_quat_w << "," << frame.imu_quat_x << "," << frame.imu_quat_y << "," << frame.imu_quat_z
          << "," << frame.imu_gyro_x << "," << frame.imu_gyro_y << "," << frame.imu_gyro_z
          << "," << frame.imu_accel_x << "," << frame.imu_accel_y << "," << frame.imu_accel_z;
      for (const auto& name : diag_file_actuator_names_) {
        double cmd_effort = 0.0;
        double state_effort = std::numeric_limits<double>::quiet_NaN();
        for (size_t ai = 0; ai < frame.actuator_names.size(); ++ai) {
          if (frame.actuator_names[ai] != name) continue;
          if (IsParallelLegActuator(name) && ai < frame.actuator_cmd_effort.size()) {
            cmd_effort = frame.actuator_cmd_effort[ai];
          }
          if (ai < frame.actuator_state_effort.size()) {
            state_effort = frame.actuator_state_effort[ai];
          }
          break;
        }
        row << "," << cmd_effort << "," << state_effort;
      }
      if (diag_record_every_control_tick_) {
        row << "," << frame.sample_index << "," << frame.policy_inference;
      }
      if (!diag_logger_.WriteTextLine(row.str())) {
        FinalizeDiagLogging("write_error");
      } else {
        ++diag_log_count_;
      }
      if (diag_logging_triggered_ && frame.sample_index + 1 >= diag_log_max_count_) {
        FinalizeDiagLogging("frame_limit");
      }
    }

    diag_read_idx_.store((read_idx + 1) % diag_ring_.size(), std::memory_order_release);
  }
}

void RLController::Update() {
  UpdateStateEstimation();
  // compute observation & actions
  // 重入首周期作为新节拍起点(第 0 拍强制推理)；之后在 decimation 整数倍推理(0,20,40...)
  bool do_infer = false;
  if (force_infer_) {
    force_infer_ = false;
    loop_count_ = 0;
    do_infer = true;
  }
  const bool inference_tick = do_infer || loop_count_ % walk_step_conf_.decimation == 0;
  if (inference_tick) {
    ComputeObservation();
    ComputeActions();
    UpdateAnkleTargets();
  }
  // 在 ControlModule 合并并发布本拍命令后，同步采样 CSV 和 BIN。
  diag_policy_inference_ = inference_tick;
  diag_pending_frame_ = inference_tick || diag_record_every_control_tick_;
  loop_count_++;
}

void RLController::UpdateAnkleTargets() {
  if (!ankle_target_limiter_) return;
  for (std::size_t side = 0; side < ankle_target_indices_.size(); ++side) {
    const auto& indices = ankle_target_indices_[side];
    const auto raw_position = [&](int index) {
      return actions_[index] * walk_step_conf_.action_scale + joint_conf_.init_state(index);
    };
    const auto target = ankle_target_limiter_->Limit({raw_position(indices[0]), raw_position(indices[1])}, side == 0);
    limited_ankle_targets_[indices[0]] = target[0];
    limited_ankle_targets_[indices[1]] = target[1];
  }
}

my_ros2_proto::msg::JointCommand RLController::GetJointCmdData() {
  my_ros2_proto::msg::JointCommand joint_cmd;
  joint_cmd.name = joint_names_;
  joint_cmd.position.resize(joint_names_.size());
  joint_cmd.velocity.resize(joint_names_.size());
  joint_cmd.effort.resize(joint_names_.size());
  joint_cmd.damping.resize(joint_names_.size());
  joint_cmd.stiffness.resize(joint_names_.size());

  // 交接过渡进度：s∈[0,1)，1 表示过渡完成（直接用 r31 输出）
  const bool trans = transition_active_;
  const double s = (trans && transition_total_cycles_ > 0)
                       ? std::min(1.0, static_cast<double>(transition_cycle_) /
                                           static_cast<double>(transition_total_cycles_))
                       : 1.0;
  auto lerp = [](double a, double b, double t) { return a + (b - a) * t; };

  // get action
  for (int ii = 0; ii < onnx_conf_.actions_size; ii++) {
    scalar_t pos_des = actions_[ii] * walk_step_conf_.action_scale + joint_conf_.init_state(ii);
    double stiffness = joint_conf_.stiffness(ii);
    double damping = joint_conf_.damping(ii);

    const bool is_parallel =
        lpf_conf_.paralle_list.find(joint_names_[ii]) != lpf_conf_.paralle_list.end();

    // walk_diag 采样：记录 r31 目标（滤波前）与本拍滤波后/力矩
    pd_pos_des_raw_[ii] = pos_des;
    pd_pos_des_lpf_[ii] = std::numeric_limits<double>::quiet_NaN();
    pd_tau_des_raw_[ii] = std::numeric_limits<double>::quiet_NaN();
    pd_tau_des_lpf_[ii] = std::numeric_limits<double>::quiet_NaN();
    pd_is_parallel_[ii] = is_parallel ? 1 : 0;

    // 先算出 r31 自身的目标命令
    double out_pos = 0.0, out_eff = 0.0, out_kp = 0.0, out_kd = 0.0;
    if (!is_parallel) {
      // 串联：位置 + 增益
      double pos_des_out = pos_des;
      if (lpf_conf_.serial_enabled) {
        low_pass_filters_[ii].input(pos_des);
        pos_des_out = low_pass_filters_[ii].output();
      }
      pd_pos_des_lpf_[ii] = pos_des_out;
      out_pos = pos_des_out;
      out_eff = 0.0;
      out_kp = stiffness;
      out_kd = damping;
    } else {
      // 并联踝：由本控制器 PD 算出目标力矩；位置/增益置 0（纯力矩通道）
      const double pd_target = ankle_target_limiter_ ? limited_ankle_targets_[ii] : pos_des;
      double tau_des = stiffness * (pd_target - propri_.joint_pos[ii]) + damping * (0.0 - propri_.joint_vel[ii]);
      double tau_des_out = tau_des;
      if (lpf_conf_.ankle_enabled) {
        ankle_low_pass_filters_[ii].input(tau_des);
        tau_des_out = ankle_low_pass_filters_[ii].output();
      }
      pd_tau_des_raw_[ii] = tau_des;
      pd_tau_des_lpf_[ii] = tau_des_out;
      out_pos = 0.0;
      out_eff = tau_des_out;
      out_kp = 0.0;
      out_kd = 0.0;
    }

    // 交接过渡：从切换前最后一拍实际下发命令平滑切到 r31 输出
    if (trans && s < 1.0) {
      if (!is_parallel) {
        // 串联髋/膝：位置、Kp、Kd 一起从上一拍线性过渡到 r31
        out_pos = lerp(trans_pos_[ii], out_pos, s);
        out_kp = lerp(trans_kp_[ii], out_kp, s);
        out_kd = lerp(trans_kd_[ii], out_kd, s);
        out_eff = 0.0;
      } else {
        // 并联踝：增益衰减期保持上一拍站立位置目标（驱动对 position 做逆解，
        // 有增益时把 position 插向力矩占位 0 会额外改变电机位置目标），
        // Kp/Kd 线性降到 0，同时引入 r31 力矩；增益归零后才切到纯力矩(pos=0)。
        const double kp = lerp(trans_kp_[ii], 0.0, s);
        const double kd = lerp(trans_kd_[ii], 0.0, s);
        out_pos = (kp > 0.0) ? trans_pos_[ii] : 0.0;
        out_eff = lerp(trans_eff_[ii], out_eff, s);
        out_kp = kp;
        out_kd = kd;
      }
    }

    joint_cmd.position[ii] = out_pos;
    joint_cmd.velocity[ii] = 0.0;
    joint_cmd.effort[ii] = out_eff;
    joint_cmd.stiffness[ii] = out_kp;
    joint_cmd.damping[ii] = out_kd;
    last_actions_(ii, 0) = actions_[ii];
  }

  // 推进过渡计数；到达总周期后关闭，此后即为纯 r31 输出
  if (transition_active_) {
    if (++transition_cycle_ >= transition_total_cycles_) {
      transition_active_ = false;
    }
  }

  return joint_cmd;
}

void RLController::LoadModel() {
  // create env
  std::shared_ptr<Ort::Env> onnxEnvPrt(new Ort::Env(ORT_LOGGING_LEVEL_WARNING, "LeggedOnnxController"));
  Ort::SessionOptions sessionOptions;
  sessionOptions.SetInterOpNumThreads(onnx_conf_.inter_op_threads);
  sessionOptions.SetIntraOpNumThreads(onnx_conf_.intra_op_threads);
  // 禁用算子内空闲 worker 自旋，避免在管家核上持续 busy-wait 产生背景噪声
  sessionOptions.AddConfigEntry("session.intra_op.allow_spinning", "0");
  session_ptr_ = std::make_unique<Ort::Session>(*onnxEnvPrt, onnx_conf_.policy_file.c_str(), sessionOptions);

  // get input and output info
  input_names_.clear();
  output_names_.clear();
  input_shapes_.clear();
  output_shapes_.clear();

  Ort::AllocatorWithDefaultOptions allocator;
  for (size_t ii = 0; ii < session_ptr_->GetInputCount(); ++ii) {
    char* tempstring = new char[strlen(session_ptr_->GetInputNameAllocated(ii, allocator).get()) + 1];
    strcpy(tempstring, session_ptr_->GetInputNameAllocated(ii, allocator).get());
    input_names_.push_back(tempstring);
    input_shapes_.push_back(session_ptr_->GetInputTypeInfo(ii).GetTensorTypeAndShapeInfo().GetShape());
  }

  for (size_t ii = 0; ii < session_ptr_->GetOutputCount(); ++ii) {
    char* tempstring = new char[strlen(session_ptr_->GetOutputNameAllocated(ii, allocator).get()) + 1];
    strcpy(tempstring, session_ptr_->GetOutputNameAllocated(ii, allocator).get());
    output_names_.push_back(tempstring);
    output_shapes_.push_back(session_ptr_->GetOutputTypeInfo(ii).GetTensorTypeAndShapeInfo().GetShape());
  }
}

void RLController::UpdateStateEstimation() {
  {
    std::shared_lock<std::shared_mutex> lock(joint_state_mutex_);
    for (size_t ii = 0; ii < onnx_conf_.actions_size; ++ii) {
      std::string joint_name = joint_names_[ii];
      propri_.joint_pos(ii) = joint_state_data_.position[ii];
      propri_.joint_vel(ii) = joint_state_data_.velocity[ii];
      propri_.joint_effort(ii) = joint_state_data_.effort[ii];
    }
  }

  {
    std::shared_lock<std::shared_mutex> lock(imu_mutex_);
    propri_.base_ang_vel(0) = imu_data_.angular_velocity.x;
    propri_.base_ang_vel(1) = imu_data_.angular_velocity.y;
    propri_.base_ang_vel(2) = imu_data_.angular_velocity.z;

    vector3_t gravity_vector(0, 0, -1);
    quaternion_t quat;
    quat.x() = imu_data_.orientation.x;
    quat.y() = imu_data_.orientation.y;
    quat.z() = imu_data_.orientation.z;
    quat.w() = imu_data_.orientation.w;
    propri_.imu_quat = quat;
    propri_.imu_accel(0) = imu_data_.linear_acceleration.x;
    propri_.imu_accel(1) = imu_data_.linear_acceleration.y;
    propri_.imu_accel(2) = imu_data_.linear_acceleration.z;
    matrix_t inverse_rot = GetRotationMatrixFromZyxEulerAngles(QuatToZyx(quat)).inverse();
    propri_.projected_gravity = inverse_rot * gravity_vector;
    propri_.base_euler_xyz = QuatToXyz(quat);
  }
}

void RLController::ComputeObservation() {
  // actions
  vector_t propri_obs(onnx_conf_.observations_size);
  {
    std::shared_lock<std::shared_mutex> lock(joy_mutex_);
    double phase;
    const double command_age = std::chrono::duration<double>(
        std::chrono::steady_clock::now() - joy_command_time_).count();
    const bool cmd_timed_out =
        walk_step_conf_.cmd_timeout_s > 0.0 && command_age >= walk_step_conf_.cmd_timeout_s;
    // 站→走交接过渡期内强制零速站立（phase_time_ 保持 0），待 Kp/Kd 与并联踝切完后再放行行走指令，
    // 避免 constant 模式下 0.05s 即注入 0.4 m/s 与 pd_stand(Kp=300) 硬打架导致首步受阻。
    const auto command = (transition_active_ || cmd_timed_out)
                             ? geometry_msgs::msg::Twist{}
                             : joy_data_;
    double cmd_norm = std::sqrt(Square(command.linear.x) + Square(command.linear.y) + Square(command.angular.z));
    if (r31_mode_) {
      // r31: 相位按策略步累计(每步 decimation*0.001 秒)，站立时清零；与训练 0.7s 周期一致
      if (walk_step_conf_.sw_mode && cmd_norm <= walk_step_conf_.cmd_threshold) {
        phase_time_ = 0.0;
      } else {
        phase_time_ += 0.001 * walk_step_conf_.decimation;
      }
      phase = phase_time_ / walk_step_conf_.cycle_time;
    } else {
      // 旧策略：沿用墙钟相位
      phase = duration<double>(high_resolution_clock::now().time_since_epoch()).count();
      if (walk_step_conf_.sw_mode && cmd_norm <= walk_step_conf_.cmd_threshold) {
        phase = 0;
      }
      phase = phase / walk_step_conf_.cycle_time;
    }

    // walk_diag：记录策略本拍实际读到的指令与相位
    obs_phase_sin_ = sin(2 * M_PI * phase);
    obs_phase_cos_ = cos(2 * M_PI * phase);
    obs_cmd_linear_x_ = command.linear.x;
    obs_cmd_linear_y_ = command.linear.y;
    obs_cmd_angular_z_ = command.angular.z;

    // clang-format off
    propri_obs << obs_phase_sin_,  // 1
                  obs_phase_cos_,  // 1
                  command.linear.x * obs_scales_.lin_vel, // 1
                  command.linear.y * obs_scales_.lin_vel, // 1
                  command.angular.z, // 1
                  (propri_.joint_pos - joint_conf_.init_state) * obs_scales_.dof_pos, // action_size
                  propri_.joint_vel * obs_scales_.dof_vel, // action_size
                  last_actions_, // action_size
                  propri_.base_ang_vel * obs_scales_.ang_vel, // 3
                  propri_.base_euler_xyz * obs_scales_.quat; // 3
    // clang-format on
  }

  if (is_first_frame_) {
    for (size_t ii = 0; ii < joint_names_.size(); ++ii) {
      if (lpf_conf_.paralle_list.find(joint_names_[ii]) == lpf_conf_.paralle_list.end()) {
        // serial
        low_pass_filters_[ii].init(propri_.joint_pos[ii]);
      } else {
        // parallel
        ankle_low_pass_filters_[ii].init(0);
      }
    }

    if (r31_mode_) {
      // r31/100Hz: 清零上一动作与历史，下面只追加一帧新观测(与训练 reset 一致)
      last_actions_.setZero();
      for (int ii = 5 + onnx_conf_.actions_size * 2; ii < 5 + onnx_conf_.actions_size * 3; ++ii) {
        propri_obs(ii, 0) = 0.0;
      }
      propri_history_buffer_.setZero();
      std::cerr << "[rl_history] zero-prefix reset (label="
                << (model_label_.empty() ? std::string("-") : model_label_)
                << " window=" << history_len_ << " frames)" << std::endl;
    } else {
      // 旧策略：当前观测的上一动作段清零后，用它填满整个历史缓冲
      for (int ii = 5 + onnx_conf_.actions_size * 2; ii < 5 + onnx_conf_.actions_size * 3; ++ii) {
        propri_obs(ii, 0) = 0.0;
      }
      for (int ii = 0; ii < onnx_conf_.num_hist; ++ii) {
        propri_history_buffer_.segment(ii * onnx_conf_.observations_size, onnx_conf_.observations_size) = propri_obs.cast<float>();
      }
    }
    is_first_frame_ = false;
  }

  const int obs_dim = onnx_conf_.observations_size;
  propri_history_buffer_.head(propri_history_buffer_.size() - obs_dim) =
      propri_history_buffer_.tail(propri_history_buffer_.size() - obs_dim);
  propri_history_buffer_.tail(obs_dim) = propri_obs.cast<float>();

  // 100Hz: 每推理拍入一帧，ONNX 输入取 (num_hist-1)*stride+1 窗口内 [::stride] 的 66 帧，
  // 与训练 100Hz（deque 131 帧、20ms 抽样、最新帧必含）一致；stride=1 即旧行为。
  const int stride = walk_step_conf_.history_stride;
  for (int hh = 0; hh < onnx_conf_.num_hist; ++hh) {
    const int src = hh * stride * obs_dim;
    for (int jj = 0; jj < obs_dim; ++jj) {
      observations_[hh * obs_dim + jj] = propri_history_buffer_[src + jj];
    }
  }
  // limit observations range
  scalar_t obs_min = -onnx_conf_.observations_clip;
  scalar_t obs_max = onnx_conf_.observations_clip;
  std::transform(observations_.begin(), observations_.end(), observations_.begin(),
                 [obs_min, obs_max](scalar_t x) { 
                   return std::max(obs_min, std::min(obs_max, x));
                 });
}

void RLController::ComputeActions() {
  // create input tensor object
  std::vector<Ort::Value> input_tensor;
  input_tensor.push_back(Ort::Value::CreateTensor<float>(memory_info_, observations_.data(), observations_.size(), input_shapes_[0].data(),input_shapes_[0].size()));

  std::vector<Ort::Value> output_values = session_ptr_->Run(Ort::RunOptions{}, input_names_.data(), input_tensor.data(), 1, output_names_.data(), 1);

  for (int i = 0; i < onnx_conf_.actions_size; ++i) {
    actions_[i] = *(output_values[0].GetTensorMutableData<float>() + i);
  }
  // limit action range
  scalar_t action_min = -onnx_conf_.actions_clip;
  scalar_t action_max = onnx_conf_.actions_clip;
  std::transform(actions_.begin(), actions_.end(), actions_.begin(),
                 [action_min, action_max](scalar_t x) {
                   return std::max(action_min, std::min(action_max, x));
                 });
}

} // namespace xyber_x1_infer::
