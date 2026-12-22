#include "control_module/party_mimic_controller.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <ctime>
#include <iomanip>
#include <sstream>
#include <stdexcept>

#include "control_module/global.h"

namespace xyber_x1_infer::rl_control_module {

namespace {

constexpr double kMotionFps = 50.0;
constexpr double kRadToDeg = 180.0 / 3.14159265358979323846;

vector_t LoadVector(const YAML::Node& node, size_t expected_size, const std::string& name) {
  auto vec = node.as<std::vector<double>>();
  if (vec.size() != expected_size) {
    throw std::runtime_error("PartyMimicController: '" + name + "' length (" +
                             std::to_string(vec.size()) + ") != joint_list size (" +
                             std::to_string(expected_size) + ")");
  }
  return Eigen::Map<const vector_t>(vec.data(), static_cast<Eigen::Index>(vec.size()));
}

int FindJointIndex(const std::vector<std::string>& joints, const std::string& target) {
  for (size_t i = 0; i < joints.size(); ++i) {
    if (joints[i] == target) return static_cast<int>(i);
  }
  return -1;
}

int64_t NowRealtimeNs() {
  using namespace std::chrono;
  return duration_cast<nanoseconds>(system_clock::now().time_since_epoch()).count();
}

int64_t NowSteadyNs() {
  using namespace std::chrono;
  return duration_cast<nanoseconds>(steady_clock::now().time_since_epoch()).count();
}

std::string FormatTimestampForFilename(int64_t ts_ns) {
  const std::time_t sec = static_cast<std::time_t>(ts_ns / 1000000000LL);
  std::tm tm_buf{};
  localtime_r(&sec, &tm_buf);
  char buf[32];
  std::snprintf(buf, sizeof(buf), "%04d%02d%02d_%02d%02d%02d", tm_buf.tm_year + 1900,
                tm_buf.tm_mon + 1, tm_buf.tm_mday, tm_buf.tm_hour, tm_buf.tm_min, tm_buf.tm_sec);
  return std::string(buf);
}

party_mimic::Vec4d QuatConj(const party_mimic::Vec4d& q) {
  return {q[0], -q[1], -q[2], -q[3]};
}

}  // namespace

PartyMimicController::PartyMimicController(bool use_sim_handles)
    : ControllerBase(use_sim_handles),
      memory_info_(Ort::MemoryInfo::CreateCpu(OrtArenaAllocator, OrtMemTypeDefault)) {}

PartyMimicController::~PartyMimicController() { StopLoggingWorker(); }

void PartyMimicController::Init(const YAML::Node& cfg_node) {
  joint_names_ = cfg_node["joint_list"].as<std::vector<std::string>>();
  num_joints_ = static_cast<int>(joint_names_.size());
  if (num_joints_ <= 0) {
    throw std::runtime_error("PartyMimicController: joint_list is empty");
  }
  if (static_cast<size_t>(num_joints_) > kMaxDiagJoints) {
    throw std::runtime_error("PartyMimicController: num_joints exceeds kMaxDiagJoints");
  }

  joint_state_data_.name = joint_names_;
  joint_state_data_.position.assign(joint_names_.size(), 0.0);
  joint_state_data_.velocity.assign(joint_names_.size(), 0.0);
  joint_state_data_.effort.assign(joint_names_.size(), 0.0);

  joint_conf_.init_state = LoadVector(cfg_node["init_state"], joint_names_.size(), "init_state");
  joint_conf_.stiffness = LoadVector(cfg_node["stiffness"], joint_names_.size(), "stiffness");
  joint_conf_.damping = LoadVector(cfg_node["damping"], joint_names_.size(), "damping");
  default_joint_pos_vec_.assign(joint_conf_.init_state.data(),
                                joint_conf_.init_state.data() + joint_conf_.init_state.size());

  // action_scale: supports per-joint sequence (PartyMimic standard) or scalar fallback
  if (!cfg_node["action_scale"]) {
    throw std::runtime_error("PartyMimicController: missing 'action_scale'");
  }
  if (cfg_node["action_scale"].IsSequence()) {
    action_scale_ = LoadVector(cfg_node["action_scale"], joint_names_.size(), "action_scale");
  } else {
    action_scale_ = vector_t::Constant(num_joints_, cfg_node["action_scale"].as<double>());
  }

  // Optional return-to-stand target pose (defaults to default_joint_pos / init_state)
  if (cfg_node["return_stand_pos"]) {
    const auto v = LoadVector(cfg_node["return_stand_pos"], joint_names_.size(), "return_stand_pos");
    return_stand_pos_.assign(v.data(), v.data() + v.size());
  } else {
    return_stand_pos_ = default_joint_pos_vec_;
  }

  // Optional joint position target limits (protects parallel linkage IK & mechanical stops)
  if (cfg_node["joint_pos_min"] && cfg_node["joint_pos_max"]) {
    joint_pos_min_ = LoadVector(cfg_node["joint_pos_min"], joint_names_.size(), "joint_pos_min");
    joint_pos_max_ = LoadVector(cfg_node["joint_pos_max"], joint_names_.size(), "joint_pos_max");
    for (int i = 0; i < num_joints_; ++i) {
      if (joint_pos_min_(i) > joint_pos_max_(i)) {
        throw std::runtime_error("PartyMimicController: joint_pos_min > joint_pos_max at " +
                                 joint_names_[static_cast<size_t>(i)]);
      }
    }
    has_joint_limits_ = true;
  }

  // Step / handover configuration
  if (cfg_node["step_conf"]) {
    const auto& sc = cfg_node["step_conf"];
    if (sc["decimation"]) step_conf_.decimation = sc["decimation"].as<int>();
    if (sc["handover_duration_s"]) {
      step_conf_.handover_duration_s = sc["handover_duration_s"].as<double>();
    }
  }
  if (step_conf_.decimation <= 0) {
    throw std::runtime_error("PartyMimicController: decimation must be > 0");
  }

  // First-frame alignment & tail configuration
  if (cfg_node["align_conf"]) {
    const auto& ac = cfg_node["align_conf"];
    if (ac["align_yaw"]) align_cfg_.align_yaw = ac["align_yaw"].as<bool>();
    if (ac["lead_in_seconds"]) {
      align_cfg_.lead_in_frames =
          static_cast<int>(std::lround(ac["lead_in_seconds"].as<double>() * kMotionFps));
    }
    if (ac["hold_first_seconds"]) {
      align_cfg_.hold_first_frames =
          static_cast<int>(std::lround(ac["hold_first_seconds"].as<double>() * kMotionFps));
    }
    if (ac["tail_hold_frames"]) {
      align_cfg_.tail_hold_frames = ac["tail_hold_frames"].as<int>();
    }
    if (ac["return_to_stand_seconds"]) {
      align_cfg_.return_to_stand_frames =
          static_cast<int>(std::lround(ac["return_to_stand_seconds"].as<double>() * kMotionFps));
    }
  }

  // IMU configuration (torso body DCU vs pelvis base_link)
  if (cfg_node["imu_conf"]) {
    const auto& ic = cfg_node["imu_conf"];
    if (ic["imu_frame"]) {
      const std::string frame = ic["imu_frame"].as<std::string>();
      if (frame == "torso" || frame == "body") {
        imu_conf_.use_torso_imu = true;
      } else if (frame == "pelvis" || frame == "base_link") {
        imu_conf_.use_torso_imu = false;
      } else {
        throw std::runtime_error("PartyMimicController: unknown imu_frame '" + frame +
                                 "' (expected 'torso' or 'pelvis')");
      }
    }
    if (ic["compensate_gyro"]) {
      imu_conf_.compensate_gyro = ic["compensate_gyro"].as<bool>();
    }
    if (ic["auto_level_from_accel"]) {
      imu_conf_.auto_level_from_accel = ic["auto_level_from_accel"].as<bool>();
    }
    if (ic["auto_zero_gyro_bias"]) {
      imu_conf_.auto_zero_gyro_bias = ic["auto_zero_gyro_bias"].as<bool>();
    }
    if (ic["auto_gyro_bias_max"]) {
      imu_conf_.auto_gyro_bias_max = ic["auto_gyro_bias_max"].as<double>();
    }
    if (ic["use_complementary_filter"]) {
      imu_conf_.use_complementary_filter = ic["use_complementary_filter"].as<bool>();
    }
    if (ic["cf_kp"]) {
      imu_conf_.cf_kp = std::max(0.0, ic["cf_kp"].as<double>());
    }
    if (ic["cf_acc_dev_low"]) {
      imu_conf_.cf_acc_dev_low = std::max(0.0, ic["cf_acc_dev_low"].as<double>());
    }
    if (ic["cf_acc_dev_high"]) {
      imu_conf_.cf_acc_dev_high =
          std::max(imu_conf_.cf_acc_dev_low + 1e-4, ic["cf_acc_dev_high"].as<double>());
    }
    if (ic["cf_gyro_gate_low"]) {
      imu_conf_.cf_gyro_gate_low = std::max(0.0, ic["cf_gyro_gate_low"].as<double>());
    }
    if (ic["cf_gyro_gate_high"]) {
      imu_conf_.cf_gyro_gate_high =
          std::max(imu_conf_.cf_gyro_gate_low + 1e-4, ic["cf_gyro_gate_high"].as<double>());
    }
    if (ic["stand_settle_delay_s"]) {
      imu_conf_.stand_settle_delay_s = std::max(0.0, ic["stand_settle_delay_s"].as<double>());
    }
    if (ic["stand_quiet_streak_samples"]) {
      imu_conf_.stand_quiet_streak_samples =
          std::max(0, ic["stand_quiet_streak_samples"].as<int>());
    }
    if (ic["auto_level_max_tilt_rad"]) {
      imu_conf_.auto_level_max_tilt_rad = ic["auto_level_max_tilt_rad"].as<double>();
    }
    if (ic["auto_level_max_gyro"]) {
      imu_conf_.auto_level_max_gyro = ic["auto_level_max_gyro"].as<double>();
    }
    if (ic["mount_rpy_deg"]) {
      auto mr = ic["mount_rpy_deg"].as<std::vector<double>>();
      if (mr.size() != 3) {
        throw std::runtime_error("PartyMimicController: mount_rpy_deg must have 3 elements");
      }
      imu_conf_.mount_rpy_deg = {mr[0], mr[1], mr[2]};
      if (std::abs(mr[0]) > 1e-9 || std::abs(mr[1]) > 1e-9 || std::abs(mr[2]) > 1e-9) {
        // If IMU reads q_mount_bias when robot link is level, right-multiply by conj(q_mount_bias)
        imu_conf_.q_mount_corr = QuatConj(party_mimic::RpyDegToQuat(imu_conf_.mount_rpy_deg));
        imu_conf_.has_mount_corr = true;
      }
    }
    if (ic["gyro_bias"]) {
      auto gb = ic["gyro_bias"].as<std::vector<double>>();
      if (gb.size() != 3) {
        throw std::runtime_error("PartyMimicController: gyro_bias must have 3 elements");
      }
      imu_conf_.gyro_bias = {gb[0], gb[1], gb[2]};
    }
    if (ic["max_tilt_rad"]) {
      imu_conf_.max_tilt_rad = ic["max_tilt_rad"].as<double>();
    }
  }

  lumbar_yaw_idx_ = FindJointIndex(joint_names_, "lumbar_yaw_joint");
  lumbar_roll_idx_ = FindJointIndex(joint_names_, "lumbar_roll_joint");
  lumbar_pitch_idx_ = FindJointIndex(joint_names_, "lumbar_pitch_joint");
  left_ankle_pitch_idx_ = FindJointIndex(joint_names_, "left_ankle_pitch_joint");
  left_ankle_roll_idx_ = FindJointIndex(joint_names_, "left_ankle_roll_joint");
  right_ankle_pitch_idx_ = FindJointIndex(joint_names_, "right_ankle_pitch_joint");
  right_ankle_roll_idx_ = FindJointIndex(joint_names_, "right_ankle_roll_joint");
  if (imu_conf_.use_torso_imu &&
      (lumbar_yaw_idx_ < 0 || lumbar_roll_idx_ < 0 || lumbar_pitch_idx_ < 0)) {
    throw std::runtime_error(
        "PartyMimicController: imu_frame=torso requires lumbar_{yaw,roll,pitch}_joint in "
        "joint_list");
  }

  // Lumbar measured hard-stop protection (consecutive ticks at limit -> zero torque)
  if (cfg_node["lumbar_safety_conf"]) {
    const auto& lsc = cfg_node["lumbar_safety_conf"];
    if (lsc["enabled"]) lumbar_safety_conf_.enabled = lsc["enabled"].as<bool>();
    if (lsc["pitch_min"]) lumbar_safety_conf_.pitch_min = lsc["pitch_min"].as<double>();
    if (lsc["pitch_max"]) lumbar_safety_conf_.pitch_max = lsc["pitch_max"].as<double>();
    if (lsc["roll_min"]) lumbar_safety_conf_.roll_min = lsc["roll_min"].as<double>();
    if (lsc["roll_max"]) lumbar_safety_conf_.roll_max = lsc["roll_max"].as<double>();
    if (lsc["consecutive_limit"]) {
      lumbar_safety_conf_.consecutive_limit = std::max(1, lsc["consecutive_limit"].as<int>());
    }
    if (lsc["check_at_policy_rate"]) {
      lumbar_safety_conf_.check_at_policy_rate = lsc["check_at_policy_rate"].as<bool>();
    }
    if (lumbar_safety_conf_.enabled) {
      if (lumbar_pitch_idx_ < 0 || lumbar_roll_idx_ < 0) {
        throw std::runtime_error(
            "PartyMimicController: lumbar_safety_conf requires lumbar_pitch_joint and "
            "lumbar_roll_joint in joint_list");
      }
      if (lumbar_safety_conf_.pitch_min >= lumbar_safety_conf_.pitch_max ||
          lumbar_safety_conf_.roll_min >= lumbar_safety_conf_.roll_max) {
        throw std::runtime_error("PartyMimicController: invalid lumbar_safety_conf min/max range");
      }
    }
  }

  // Parallel ankle diamond FK boundary soft barrier (prevents AnkleParallelTransmission FK fault)
  if (cfg_node["ankle_safety_conf"]) {
    const auto& asc = cfg_node["ankle_safety_conf"];
    if (asc["enabled"]) ankle_safety_conf_.enabled = asc["enabled"].as<bool>();
    if (asc["roll_coef"]) ankle_safety_conf_.roll_coef = std::abs(asc["roll_coef"].as<double>());
    if (asc["lo_soft"]) ankle_safety_conf_.lo_soft = asc["lo_soft"].as<double>();
    if (asc["hi_soft"]) ankle_safety_conf_.hi_soft = asc["hi_soft"].as<double>();
    if (asc["lo_hard"]) ankle_safety_conf_.lo_hard = asc["lo_hard"].as<double>();
    if (asc["hi_hard"]) ankle_safety_conf_.hi_hard = asc["hi_hard"].as<double>();
    if (asc["k_wall"]) ankle_safety_conf_.k_wall = std::max(0.0, asc["k_wall"].as<double>());
    if (asc["d_wall"]) ankle_safety_conf_.d_wall = std::max(0.0, asc["d_wall"].as<double>());
    if (ankle_safety_conf_.enabled) {
      if (left_ankle_pitch_idx_ < 0 || left_ankle_roll_idx_ < 0 || right_ankle_pitch_idx_ < 0 ||
          right_ankle_roll_idx_ < 0) {
        throw std::runtime_error(
            "PartyMimicController: ankle_safety_conf requires left/right ankle pitch & roll");
      }
      if (ankle_safety_conf_.lo_hard >= ankle_safety_conf_.lo_soft ||
          ankle_safety_conf_.lo_soft >= ankle_safety_conf_.hi_soft ||
          ankle_safety_conf_.hi_soft >= ankle_safety_conf_.hi_hard) {
        throw std::runtime_error(
            "PartyMimicController: invalid ankle_safety_conf ordering (lo_hard < lo_soft < "
            "hi_soft < hi_hard)");
      }
    }
  }

  // Diagnostic CSV logging configuration (background non-blocking writer)
  if (cfg_node["diag_conf"]) {
    const auto& dc = cfg_node["diag_conf"];
    if (dc["enabled"]) diag_conf_.enabled = dc["enabled"].as<bool>();
    if (dc["record_preparation"]) {
      diag_conf_.record_preparation = dc["record_preparation"].as<bool>();
    }
    if (dc["output_dir"]) diag_conf_.output_dir = dc["output_dir"].as<std::string>();
    if (dc["file_prefix"]) diag_conf_.file_prefix = dc["file_prefix"].as<std::string>();
    if (dc["max_duration_s"]) diag_conf_.max_duration_s = dc["max_duration_s"].as<double>();
  }

  // Optional unified walk + run + Charleston mode (b8 + AnalyticLocoGen + C7)
  if (cfg_node["unified_conf"]) {
    const auto& uc = cfg_node["unified_conf"];
    if (uc["enabled"]) unified_conf_.enabled = uc["enabled"].as<bool>();
    if (uc["harmonics_file"]) unified_conf_.harmonics_file = uc["harmonics_file"].as<std::string>();
    if (uc["cmd_vel_scale"]) unified_conf_.cmd_vel_scale = uc["cmd_vel_scale"].as<double>();
    if (uc["cmd_timeout_s"]) unified_conf_.cmd_timeout_s = uc["cmd_timeout_s"].as<double>();
    if (uc["auto_script_enabled"]) {
      unified_conf_.auto_script_enabled = uc["auto_script_enabled"].as<bool>();
    }
    if (uc["auto_handover_s"]) unified_conf_.auto_handover_s = uc["auto_handover_s"].as<double>();
    if (uc["auto_start_speed"]) unified_conf_.auto_start_speed = uc["auto_start_speed"].as<double>();
    if (uc["auto_start_hold_s"]) {
      unified_conf_.auto_start_hold_s = uc["auto_start_hold_s"].as<double>();
    }
    if (uc["auto_accel_end_s"]) unified_conf_.auto_accel_end_s = uc["auto_accel_end_s"].as<double>();
    if (uc["auto_target_speed"]) {
      unified_conf_.auto_target_speed = uc["auto_target_speed"].as<double>();
    }
    if (uc["auto_cruise_s"]) unified_conf_.auto_cruise_s = uc["auto_cruise_s"].as<double>();
    if (uc["vel_filter_tau_s"]) unified_conf_.vel_filter_tau_s = uc["vel_filter_tau_s"].as<double>();
    if (uc["vel_contact_height_scale"]) {
      unified_conf_.vel_contact_height_scale = uc["vel_contact_height_scale"].as<double>();
    }
    if (uc["run_switch_up"]) unified_conf_.locogen.run_switch_up = uc["run_switch_up"].as<double>();
    if (uc["run_switch_down"]) {
      unified_conf_.locogen.run_switch_down = uc["run_switch_down"].as<double>();
    }
    if (uc["min_cmd_speed"]) unified_conf_.locogen.min_cmd_speed = uc["min_cmd_speed"].as<double>();
    if (uc["max_cmd_speed"]) unified_conf_.locogen.max_cmd_speed = uc["max_cmd_speed"].as<double>();
    if (uc["cmd_deadband"]) unified_conf_.locogen.cmd_deadband = uc["cmd_deadband"].as<double>();
    if (uc["bridge_frames"]) unified_conf_.locogen.bridge_frames = uc["bridge_frames"].as<int>();
    if (uc["c7_enabled"]) unified_conf_.c7.enabled = uc["c7_enabled"].as<bool>();
    if (uc["c7_use_vel_feedback"]) {
      unified_conf_.c7.use_vel_feedback = uc["c7_use_vel_feedback"].as<bool>();
    }
    if (uc["c7_zero_brake_gain"]) {
      unified_conf_.c7.zero_brake_gain = uc["c7_zero_brake_gain"].as<double>();
    }
    if (uc["c7_params"]) {
      auto p = uc["c7_params"].as<std::vector<double>>();
      if (p.size() != 7u) {
        throw std::runtime_error("PartyMimicController: c7_params must have 7 elements");
      }
      unified_conf_.c7.hip = p[0];
      unified_conf_.c7.excursion = p[1];
      unified_conf_.c7.track = p[2];
      unified_conf_.c7.lead = p[3];
      unified_conf_.c7.slow = p[4];
      unified_conf_.c7.bias = p[5];
      unified_conf_.c7.feedback = p[6];
    }
  }

  // ONNX & motion paths
  const auto& oc = cfg_node["onnx_conf"];
  onnx_conf_.policy_file = oc["policy_file"].as<std::string>();
  onnx_conf_.motion_file = oc["motion_file"].as<std::string>();
  if (oc["actions_clip"]) onnx_conf_.actions_clip = oc["actions_clip"].as<double>();
  onnx_conf_.inter_op_threads = oc["inter_op_threads"] ? oc["inter_op_threads"].as<int>() : 1;
  onnx_conf_.intra_op_threads = oc["intra_op_threads"] ? oc["intra_op_threads"].as<int>() : 1;

  // Low-pass filter configuration (defaults disabled for PartyMimic)
  if (cfg_node["lpf_conf"]) {
    const auto& lc = cfg_node["lpf_conf"];
    if (lc["enabled"]) lpf_conf_.enabled = lc["enabled"].as<bool>();
    if (lc["wc"]) lpf_conf_.wc = lc["wc"].as<double>();
    if (lc["ts"]) lpf_conf_.ts = lc["ts"].as<double>();
    if (lc["paralle_list"]) {
      auto plist = lc["paralle_list"].as<std::vector<std::string>>();
      lpf_conf_.paralle_list = std::set<std::string>(plist.begin(), plist.end());
    }
  }

  // Load ONNX model & reference motion clip upfront (fail fast before enabling control loop)
  LoadModel();
  raw_clip_ = party_mimic::LoadMotionNpz(onnx_conf_.motion_file, joint_names_);
  if (unified_conf_.enabled) {
    if (num_joints_ != party_mimic::kUnifiedJoints ||
        goal_frames_ + 2 != party_mimic::kUnifiedWindowFrames) {
      throw std::runtime_error("PartyMimicController: unified mode requires J=29, K=10");
    }
    LoadUnifiedLocoGenModel(unified_conf_.harmonics_file);
    unified_model_.dance_frames = party_mimic::PrepareAlignedDanceFrames(raw_clip_);
    locogen_.Init(unified_model_, unified_conf_.locogen);
  }

  actions_.assign(static_cast<size_t>(num_joints_), 0.0f);
  applied_target_q_.fill(0.0);
  for (int i = 0; i < num_joints_ && i < party_mimic::kUnifiedJoints; ++i) {
    applied_target_q_[static_cast<size_t>(i)] = joint_conf_.init_state(i);
  }
  propri_.joint_pos.assign(static_cast<size_t>(num_joints_), 0.0);
  propri_.joint_vel.assign(static_cast<size_t>(num_joints_), 0.0);

  handover_start_pos_.assign(joint_names_.size(), 0.0);
  handover_start_kp_.assign(joint_names_.size(), 0.0);
  handover_start_kd_.assign(joint_names_.size(), 0.0);
  handover_start_effort_.assign(joint_names_.size(), 0.0);

  low_pass_filters_.clear();
  for (int i = 0; i < num_joints_; ++i) {
    low_pass_filters_.emplace_back(lpf_conf_.wc, lpf_conf_.ts);
  }

  if (diag_conf_.enabled) {
    StartLoggingWorker();
  }

  effective_gyro_bias_ = imu_conf_.gyro_bias;

  AIMRT_INFO(
      "[PartyMimic] Initialized: policy='{}', motion='{}' ({} frames @ {:.1f} Hz), "
      "J={}, H={}, K={}, decimation={}, imu_frame={} (comp_gyro={}, auto_level={}, "
      "auto_gyro_zero={}, cf={} [kp={:.2f}], stand_settle={:.1f}s+{}f, "
      "mount_rpy=[{:.2f},{:.2f},{:.2f}]), align_yaw={}, lead_in={}f, return_stand={}f, lpf={}, "
      "lumbar_limit_guard={} (pitch=[{:.3f},{:.3f}], roll=[{:.3f},{:.3f}], N={}), "
      "ankle_diamond_guard={} (k={:.2f}, soft=[{:.2f},{:.2f}], hard=[{:.2f},{:.2f}]), "
      "unified={} (c7={}, vel_fb={}, run_sw=[{:.2f},{:.2f}], scale={:.2f}, timeout={:.2f}s, "
      "auto_script={} [0->{:.2f}m/s in {:.1f}s, hold {:.1f}s]), "
      "diag_csv={} (dir='{}', max={}s)",
      onnx_conf_.policy_file, onnx_conf_.motion_file, raw_clip_.num_frames, raw_clip_.fps,
      num_joints_, history_steps_, goal_frames_, step_conf_.decimation,
      imu_conf_.use_torso_imu ? "torso->pelvis" : "pelvis", imu_conf_.compensate_gyro,
      imu_conf_.auto_level_from_accel, imu_conf_.auto_zero_gyro_bias,
      imu_conf_.use_complementary_filter, imu_conf_.cf_kp, imu_conf_.stand_settle_delay_s,
      imu_conf_.stand_quiet_streak_samples, imu_conf_.mount_rpy_deg[0], imu_conf_.mount_rpy_deg[1],
      imu_conf_.mount_rpy_deg[2], align_cfg_.align_yaw, align_cfg_.lead_in_frames,
      align_cfg_.return_to_stand_frames, lpf_conf_.enabled, lumbar_safety_conf_.enabled,
      lumbar_safety_conf_.pitch_min, lumbar_safety_conf_.pitch_max, lumbar_safety_conf_.roll_min,
      lumbar_safety_conf_.roll_max, lumbar_safety_conf_.consecutive_limit,
      ankle_safety_conf_.enabled, ankle_safety_conf_.roll_coef, ankle_safety_conf_.lo_soft,
      ankle_safety_conf_.hi_soft, ankle_safety_conf_.lo_hard, ankle_safety_conf_.hi_hard,
      unified_conf_.enabled, unified_conf_.c7.enabled, unified_conf_.c7.use_vel_feedback,
      unified_conf_.locogen.run_switch_down, unified_conf_.locogen.run_switch_up,
      unified_conf_.cmd_vel_scale, unified_conf_.cmd_timeout_s, unified_conf_.auto_script_enabled,
      unified_conf_.auto_target_speed, unified_conf_.auto_accel_end_s, unified_conf_.auto_cruise_s,
      diag_conf_.enabled, diag_conf_.output_dir, diag_conf_.max_duration_s);
}

void PartyMimicController::LoadUnifiedLocoGenModel(const std::string& harmonics_yaml) {
  if (harmonics_yaml.empty()) {
    throw std::runtime_error("PartyMimicController: unified_conf.harmonics_file is empty");
  }
  const YAML::Node doc = YAML::LoadFile(harmonics_yaml);
  const auto y_joints = doc["joint_names"].as<std::vector<std::string>>();
  if (y_joints != joint_names_) {
    throw std::runtime_error("PartyMimicController: harmonics joint_names != controller joint_list");
  }
  unified_model_.walk_cycle_frames = doc["walk_cycle_frames"].as<int>();
  unified_model_.run_cycle_frames = doc["run_cycle_frames"].as<int>();
  unified_model_.walk_base_speed = doc["walk_base_speed"].as<double>();
  unified_model_.run_base_speed = doc["run_base_speed"].as<double>();
  unified_model_.run_switch_speed = doc["run_switch_speed"].as<double>();
  unified_model_.stand_root_z = doc["stand_root_z"].as<double>();

  const auto sq = doc["stand_joint_pos"].as<std::vector<double>>();
  if (static_cast<int>(sq.size()) != party_mimic::kUnifiedJoints) {
    throw std::runtime_error("PartyMimicController: harmonics stand_joint_pos size mismatch");
  }
  for (int j = 0; j < party_mimic::kUnifiedJoints; ++j) {
    unified_model_.stand_joint_pos[static_cast<size_t>(j)] = sq[static_cast<size_t>(j)];
  }

  auto load_mat = [&](const char* key,
                      std::array<std::array<double, party_mimic::kUnifiedJoints>,
                                 party_mimic::kUnifiedHarmonics>& dst) {
    const auto rows = doc[key].as<std::vector<std::vector<double>>>();
    if (static_cast<int>(rows.size()) != party_mimic::kUnifiedHarmonics) {
      throw std::runtime_error(std::string("PartyMimicController: bad harmonic rows in ") + key);
    }
    for (int k = 0; k < party_mimic::kUnifiedHarmonics; ++k) {
      if (static_cast<int>(rows[static_cast<size_t>(k)].size()) != party_mimic::kUnifiedJoints) {
        throw std::runtime_error(std::string("PartyMimicController: bad harmonic cols in ") + key);
      }
      for (int j = 0; j < party_mimic::kUnifiedJoints; ++j) {
        dst[static_cast<size_t>(k)][static_cast<size_t>(j)] =
            rows[static_cast<size_t>(k)][static_cast<size_t>(j)];
      }
    }
  };
  load_mat("walk_coef_real", unified_model_.walk_re);
  load_mat("walk_coef_imag", unified_model_.walk_im);
  load_mat("run_coef_real", unified_model_.run_re);
  load_mat("run_coef_imag", unified_model_.run_im);
}

void PartyMimicController::SetCmdData(const geometry_msgs::msg::Twist joy_data) {
  ControllerBase::SetCmdData(joy_data);
  last_cmd_steady_ns_.store(NowSteadyNs(), std::memory_order_release);
}

double PartyMimicController::ReadForwardCommand() const {
  if (unified_conf_.cmd_timeout_s > 0.0) {
    const int64_t last_ns = last_cmd_steady_ns_.load(std::memory_order_acquire);
    if (last_ns <= 0) {
      return 0.0;
    }
    const double age_s = static_cast<double>(NowSteadyNs() - last_ns) * 1e-9;
    if (age_s > unified_conf_.cmd_timeout_s) {
      return 0.0;
    }
  }
  std::shared_lock<std::shared_mutex> lock(joy_mutex_);
  return joy_data_.linear.x * unified_conf_.cmd_vel_scale;
}

double PartyMimicController::ComputeAutoScriptCommand(int step_idx) {
  const double t = static_cast<double>(step_idx) / kMotionFps;
  const double t_start = std::max(0.0, unified_conf_.auto_handover_s);
  const double t_ramp0 = t_start + std::max(0.0, unified_conf_.auto_start_hold_s);
  const double t_cruise0 = std::max(t_ramp0, unified_conf_.auto_accel_end_s);
  const double t_stop = t_cruise0 + std::max(0.0, unified_conf_.auto_cruise_s);

  int phase = 0;
  double v = 0.0;
  if (t < t_start) {
    phase = 0;
    v = 0.0;
  } else if (t < t_ramp0) {
    phase = 1;
    v = unified_conf_.auto_start_speed;
  } else if (t < t_cruise0) {
    phase = 2;
    const double frac = std::clamp((t - t_ramp0) / std::max(1e-6, t_cruise0 - t_ramp0), 0.0, 1.0);
    v = unified_conf_.auto_start_speed +
        frac * (unified_conf_.auto_target_speed - unified_conf_.auto_start_speed);
  } else if (t < t_stop) {
    phase = 3;
    v = unified_conf_.auto_target_speed;
  } else {
    phase = 4;
    v = 0.0;
  }

  if (phase != auto_script_phase_) {
    auto_script_phase_ = phase;
    static constexpr const char* kPhaseNames[] = {
        "handover_stand", "smooth_start", "accel_ramp", "cruise", "brake_stop"};
    AIMRT_INFO("[PartyMimic][AutoScript] t={:.2f}s (step={}) -> {} (cmd={:.2f} m/s)", t, step_idx,
               kPhaseNames[phase], v);
  }
  return v;
}

bool PartyMimicController::TriggerUnifiedDance() {
  if (!unified_conf_.enabled) return false;
  unified_dance_requested_.store(true, std::memory_order_release);
  return true;
}

void PartyMimicController::LoadModel() {
  onnx_env_ = std::make_unique<Ort::Env>(ORT_LOGGING_LEVEL_WARNING, "PartyMimicOnnxController");
  Ort::SessionOptions session_options;
  session_options.SetInterOpNumThreads(onnx_conf_.inter_op_threads);
  session_options.SetIntraOpNumThreads(onnx_conf_.intra_op_threads);
  session_options.AddConfigEntry("session.intra_op.allow_spinning", "0");

  session_ptr_ = std::make_unique<Ort::Session>(*onnx_env_, onnx_conf_.policy_file.c_str(),
                                                session_options);

  input_name_storage_.clear();
  output_name_storage_.clear();
  input_names_.clear();
  output_names_.clear();
  input_shapes_.clear();

  idx_in_proprio_ = -1;
  idx_in_root_quat_hist_ = -1;
  idx_in_ref_joint_pos_ = -1;
  idx_in_ref_root_ = -1;
  idx_out_action_ = -1;

  Ort::AllocatorWithDefaultOptions allocator;
  const size_t num_inputs = session_ptr_->GetInputCount();
  input_name_storage_.reserve(num_inputs);
  for (size_t i = 0; i < num_inputs; ++i) {
    auto name_alloc = session_ptr_->GetInputNameAllocated(i, allocator);
    input_name_storage_.emplace_back(name_alloc.get());
    const auto shape = session_ptr_->GetInputTypeInfo(i).GetTensorTypeAndShapeInfo().GetShape();
    input_shapes_.push_back(shape);
    if (input_name_storage_.back() == "proprio") idx_in_proprio_ = static_cast<int>(i);
    else if (input_name_storage_.back() == "root_quat_hist") idx_in_root_quat_hist_ = static_cast<int>(i);
    else if (input_name_storage_.back() == "ref_joint_pos") idx_in_ref_joint_pos_ = static_cast<int>(i);
    else if (input_name_storage_.back() == "ref_root") idx_in_ref_root_ = static_cast<int>(i);
  }
  for (const auto& s : input_name_storage_) {
    input_names_.push_back(s.c_str());
  }

  const size_t num_outputs = session_ptr_->GetOutputCount();
  output_name_storage_.reserve(num_outputs);
  for (size_t i = 0; i < num_outputs; ++i) {
    auto name_alloc = session_ptr_->GetOutputNameAllocated(i, allocator);
    output_name_storage_.emplace_back(name_alloc.get());
    if (output_name_storage_.back() == "action") idx_out_action_ = static_cast<int>(i);
  }
  for (const auto& s : output_name_storage_) {
    output_names_.push_back(s.c_str());
  }

  if (idx_in_proprio_ < 0 || idx_in_root_quat_hist_ < 0 || idx_in_ref_joint_pos_ < 0 ||
      idx_in_ref_root_ < 0 || idx_out_action_ < 0) {
    throw std::runtime_error(
        "PartyMimicController: ONNX graph must have inputs {proprio, root_quat_hist, "
        "ref_joint_pos, ref_root} and output {action}");
  }

  auto flat_dim = [](const std::vector<int64_t>& sh) -> int64_t {
    int64_t total = 1;
    for (int64_t d : sh) total *= d;
    return total;
  };

  const int64_t proprio_dim = flat_dim(input_shapes_[static_cast<size_t>(idx_in_proprio_)]);
  const int64_t quat_dim = flat_dim(input_shapes_[static_cast<size_t>(idx_in_root_quat_hist_)]);
  const int64_t ref_jp_dim = flat_dim(input_shapes_[static_cast<size_t>(idx_in_ref_joint_pos_)]);
  const int64_t ref_root_dim = flat_dim(input_shapes_[static_cast<size_t>(idx_in_ref_root_)]);

  const int64_t P = 3 * static_cast<int64_t>(num_joints_) + 6;
  if (proprio_dim <= 0 || proprio_dim % P != 0) {
    throw std::runtime_error("PartyMimicController: invalid proprio input size " +
                             std::to_string(proprio_dim));
  }
  history_steps_ = static_cast<int>(proprio_dim / P);
  if (quat_dim != static_cast<int64_t>(history_steps_) * 8) {
    throw std::runtime_error("PartyMimicController: root_quat_hist size mismatch");
  }

  if (ref_jp_dim <= 0 || ref_jp_dim % num_joints_ != 0) {
    throw std::runtime_error("PartyMimicController: invalid ref_joint_pos input size " +
                             std::to_string(ref_jp_dim));
  }
  const int64_t window = ref_jp_dim / num_joints_;
  if (window < 3 || ref_root_dim != window * 7) {
    throw std::runtime_error("PartyMimicController: ref_root size mismatch");
  }
  goal_frames_ = static_cast<int>(window - 2);

  const auto out_shape =
      session_ptr_->GetOutputTypeInfo(static_cast<size_t>(idx_out_action_))
          .GetTensorTypeAndShapeInfo()
          .GetShape();
  if (flat_dim(out_shape) != num_joints_) {
    throw std::runtime_error("PartyMimicController: ONNX action output size != num_joints");
  }
}

void PartyMimicController::RestartController() {
  is_first_frame_.store(true);
  loop_count_ = 0;
  fault_mode_ = FaultMode::kNone;
  lumbar_limit_hit_count_ = 0;
  logged_clip_start_ = false;
  logged_clip_finish_ = false;
  has_handover_ = false;
  handover_steps_total_ = 0;
  handover_step_count_ = 0;
  diag_pending_frame_ = false;
  effective_gyro_bias_ = imu_conf_.gyro_bias;
  q_world_level_ = {1.0, 0.0, 0.0, 0.0};
  world_level_tilt_deg_ = 0.0;
  world_level_samples_ = 0;
  cf_initialized_ = false;
  q_cf_ = {1.0, 0.0, 0.0, 0.0};
  cf_g_ref_ = 9.81;
  cf_last_steady_ns_ = 0;
  unified_dance_requested_.store(false, std::memory_order_release);
  last_cmd_steady_ns_.store(0, std::memory_order_release);
  auto_script_phase_ = -1;
  ControllerBase::SetCmdData(geometry_msgs::msg::Twist{});
  unified_est_vel_w_ = {0.0, 0.0, 0.0};
  vel_est_.Reset();
  std::fill(actions_.begin(), actions_.end(), 0.0f);
  for (int i = 0; i < num_joints_ && i < party_mimic::kUnifiedJoints; ++i) {
    applied_target_q_[static_cast<size_t>(i)] = joint_conf_.init_state(i);
  }
}

void PartyMimicController::SetImuData(const sensor_msgs::msg::Imu imu_data) {
  ControllerBase::SetImuData(imu_data);
  const bool need_calib = imu_conf_.auto_level_from_accel || imu_conf_.auto_zero_gyro_bias ||
                          imu_conf_.use_complementary_filter;
  if (!need_calib || !is_first_frame_.load(std::memory_order_acquire)) {
    return;
  }

  const int64_t now_ns = NowSteadyNs();
  const double qw = imu_data.orientation.w;
  const double qx = imu_data.orientation.x;
  const double qy = imu_data.orientation.y;
  const double qz = imu_data.orientation.z;
  const double qn = std::sqrt(qw * qw + qx * qx + qy * qy + qz * qz);
  const party_mimic::Vec3d raw_w{imu_data.angular_velocity.x, imu_data.angular_velocity.y,
                                 imu_data.angular_velocity.z};
  const party_mimic::Vec3d raw_a{imu_data.linear_acceleration.x, imu_data.linear_acceleration.y,
                                 imu_data.linear_acceleration.z};
  const double wn =
      std::sqrt(raw_w[0] * raw_w[0] + raw_w[1] * raw_w[1] + raw_w[2] * raw_w[2]);
  const double an =
      std::sqrt(raw_a[0] * raw_a[0] + raw_a[1] * raw_a[1] + raw_a[2] * raw_a[2]);

  std::lock_guard<std::mutex> lock(calib_buf_mutex_);

  // Only collect calibration samples after the robot has entered stand mode and finished settling
  // from the zero->stand transition wobble (fallback: if system state was never notified, e.g.
  // standalone unit/sim launch, still allow quiet-streak collection).
  if (seen_system_state_) {
    if (!in_stand_mode_) {
      calib_quiet_streak_ = 0;
      has_prev_calib_imu_ = false;
      return;
    }
    const int64_t settle_ns =
        static_cast<int64_t>(std::llround(imu_conf_.stand_settle_delay_s * 1e9));
    if (now_ns - stand_enter_steady_ns_ < settle_ns) {
      calib_quiet_streak_ = 0;
      has_prev_calib_imu_ = false;
      return;
    }
  }

  const bool basic_ok = std::isfinite(qn) && qn >= 0.5 && std::isfinite(wn) &&
                        wn <= imu_conf_.auto_level_max_gyro && std::isfinite(an) && an >= 8.8 &&
                        an <= 10.9;
  bool delta_ok = true;
  if (basic_ok && has_prev_calib_imu_) {
    const double dw = std::sqrt(
        (raw_w[0] - prev_calib_w_[0]) * (raw_w[0] - prev_calib_w_[0]) +
        (raw_w[1] - prev_calib_w_[1]) * (raw_w[1] - prev_calib_w_[1]) +
        (raw_w[2] - prev_calib_w_[2]) * (raw_w[2] - prev_calib_w_[2]));
    const double da = std::sqrt(
        (raw_a[0] - prev_calib_a_[0]) * (raw_a[0] - prev_calib_a_[0]) +
        (raw_a[1] - prev_calib_a_[1]) * (raw_a[1] - prev_calib_a_[1]) +
        (raw_a[2] - prev_calib_a_[2]) * (raw_a[2] - prev_calib_a_[2]));
    if (dw > 0.05 || da > 0.35) {
      delta_ok = false;
    }
  }

  if (std::isfinite(wn) && std::isfinite(an)) {
    prev_calib_w_ = raw_w;
    prev_calib_a_ = raw_a;
    has_prev_calib_imu_ = true;
  }

  if (!basic_ok || !delta_ok) {
    // Robot is still swaying or got bumped -> reset quiet streak without discarding an already
    // collected settled window unless stand mode itself is re-entered.
    calib_quiet_streak_ = 0;
    return;
  }

  ++calib_quiet_streak_;
  if (calib_quiet_streak_ < imu_conf_.stand_quiet_streak_samples) {
    return;
  }

  const party_mimic::Vec4d q_unit{qw / qn, qx / qn, qy / qn, qz / qn};
  calib_buf_[calib_buf_head_] = CalibSample{now_ns, raw_w, raw_a, q_unit};
  calib_buf_head_ = (calib_buf_head_ + 1) % kCalibBufCapacity;
  if (calib_buf_count_ < kCalibBufCapacity) {
    ++calib_buf_count_;
  }
}

void PartyMimicController::SetTransitionStartCommand(
    const my_ros2_proto::msg::JointCommand& prev_cmd, int32_t control_freq) {
  if (step_conf_.handover_duration_s <= 0.0 || control_freq <= 0 || prev_cmd.name.empty()) {
    has_handover_ = false;
    return;
  }
  std::unordered_map<std::string, size_t> prev_index;
  prev_index.reserve(prev_cmd.name.size());
  for (size_t i = 0; i < prev_cmd.name.size(); ++i) {
    prev_index[prev_cmd.name[i]] = i;
  }
  for (size_t i = 0; i < joint_names_.size(); ++i) {
    const auto it = prev_index.find(joint_names_[i]);
    if (it == prev_index.end()) {
      has_handover_ = false;
      return;
    }
    const size_t pi = it->second;
    handover_start_pos_[i] = prev_cmd.position[pi];
    handover_start_kp_[i] = prev_cmd.stiffness[pi];
    handover_start_kd_[i] = prev_cmd.damping[pi];
    handover_start_effort_[i] = prev_cmd.effort[pi];
  }
  handover_steps_total_ =
      std::max(1, static_cast<int>(std::lround(step_conf_.handover_duration_s * control_freq)));
  handover_step_count_ = 0;
  has_handover_ = true;
}

void PartyMimicController::SetDiagState(const std::string& state, bool active) {
  // Always track stand settling state for post-settle IMU calibration, even if diag CSV is off.
  {
    std::lock_guard<std::mutex> lock(calib_buf_mutex_);
    seen_system_state_ = true;
    if (!active && state == "stand") {
      in_stand_mode_ = true;
      stand_enter_steady_ns_ = NowSteadyNs();
      calib_buf_head_ = 0;
      calib_buf_count_ = 0;
      calib_quiet_streak_ = 0;
      has_prev_calib_imu_ = false;
    } else if (!active) {
      // Leaving stand into zero/other non-dance state: invalidate old stand samples.
      in_stand_mode_ = false;
      calib_buf_head_ = 0;
      calib_buf_count_ = 0;
      calib_quiet_streak_ = 0;
      has_prev_calib_imu_ = false;
    } else {
      // Entering dance mode: preserve calib_buf_ so frame 0 can consume the settled stand window.
      in_stand_mode_ = false;
    }
  }

  if (!diag_conf_.enabled) return;
  if (!diag_conf_.record_preparation && !active) {
    prep_state_ = nullptr;
    SetLoggingActive(false);
    return;
  }
  const bool continuing = prep_state_ && state == "stand" && !active;
  prep_state_ = nullptr;
  if (!active && state == "zero") prep_state_ = "zero";
  if (continuing) prep_state_ = "stand";
  prep_tick_ = 0;
  if (!continuing) SetLoggingActive(active || prep_state_ != nullptr);
}

void PartyMimicController::RecordPreparation(
    const my_ros2_proto::msg::JointCommand& cmd,
    const std::unordered_map<std::string, int>& indices,
    const std::map<std::string, double>& offsets) {
  if (!prep_state_ || prep_tick_++ % step_conf_.decimation != 0) return;
  // Only sample feedback. Never run the policy or reuse a previous dance's leveling.
  const bool valid = UpdateStateEstimation(false);
  auto& f = diag_staging_frame_;
  f = DiagFrame{};
  f.frame_idx = -1;
  f.ref_q = {1.0, 0.0, 0.0, 0.0};
  f.preparation = prep_state_;
  f.imu_valid = valid;
  f.session_id = diag_active_session_.load(std::memory_order_acquire);
  f.timestamp_ns = NowRealtimeNs();
  f.loop_count = prep_tick_ - 1;
  f.raw_imu_q = propri_.raw_imu_quat;
  f.raw_imu_w = propri_.raw_imu_gyro;
  f.raw_imu_a = propri_.raw_imu_accel;
  if (valid) {
    f.pelvis_q = propri_.base_quat_wxyz;
    f.pelvis_w = propri_.base_ang_vel;
    f.motion_q = f.pelvis_q;
    f.g_b = party_mimic::ProjectedGravityFromQuat(f.pelvis_q);
  }
  f.num_joints = num_joints_;
  for (int i = 0; i < num_joints_; ++i) {
    const auto& name = joint_names_[i];
    f.q[i] = propri_.joint_pos[i];
    f.qd[i] = propri_.joint_vel[i];
    f.ref_q_j[i] = f.act[i] = f.pos_des[i] = NAN;
    const auto it = indices.find(name);
    if (it == indices.end() || static_cast<size_t>(it->second) >= cmd.name.size() ||
        cmd.name[it->second] != name) {
      f.pub_pos[i] = f.pub_eff[i] = f.pub_kp[i] = f.pub_kd[i] = NAN;
      continue;
    }
    const size_t j = it->second;
    const auto off = offsets.find(name);
    f.pub_pos[i] = cmd.position[j] - (off == offsets.end() ? 0.0 : off->second);
    f.pub_eff[i] = cmd.effort[j];
    f.pub_kp[i] = cmd.stiffness[j];
    f.pub_kd[i] = cmd.damping[j];
  }
  PushDiagFrame(f);
}

void PartyMimicController::SetLoggingActive(bool active) {
  if (!diag_conf_.enabled) return;
  diag_active_session_.store(active ? ++diag_next_session_ : 0, std::memory_order_release);
}

void PartyMimicController::StartLoggingWorker() {
  if (diag_worker_started_.exchange(true, std::memory_order_acq_rel)) return;
  diag_worker_running_.store(true, std::memory_order_release);
  try {
    diag_worker_thread_ = std::thread([this]() { LoggingWorkerLoop(); });
  } catch (...) {
    diag_worker_running_.store(false, std::memory_order_release);
    diag_worker_started_.store(false, std::memory_order_release);
    throw;
  }
}

void PartyMimicController::StopLoggingWorker() {
  if (!diag_worker_started_.exchange(false, std::memory_order_acq_rel)) return;
  diag_active_session_.store(0, std::memory_order_release);
  diag_worker_running_.store(false, std::memory_order_release);
  if (diag_worker_thread_.joinable()) {
    diag_worker_thread_.join();
  }
}

void PartyMimicController::LoggingWorkerLoop() {
  using namespace std::chrono;
  auto last_flush = steady_clock::now();
  while (diag_worker_running_.load(std::memory_order_acquire)) {
    DrainDiagBuffer();
    const auto now = steady_clock::now();
    if (diag_file_session_ != 0) {
      const uint64_t active = diag_active_session_.load(std::memory_order_acquire);
      const bool empty = (diag_read_idx_.load(std::memory_order_relaxed) ==
                          diag_write_idx_.load(std::memory_order_acquire));
      if (active != diag_file_session_ && empty) {
        CloseDiagSessionFile("session_end");
      } else if (diag_logger_.IsOpen() && (now - last_flush >= milliseconds(500))) {
        (void)diag_logger_.Flush();
        last_flush = now;
      }
    }
    std::this_thread::sleep_for(milliseconds(10));
  }
  DrainDiagBuffer();
  if (diag_file_session_ != 0) {
    CloseDiagSessionFile("shutdown");
  }
}

void PartyMimicController::OpenDiagSessionFile(uint64_t session_id, int64_t first_ts_ns, bool preparation) {
  if (diag_file_session_ != 0) {
    CloseDiagSessionFile("next_session");
  }
  std::string dir = diag_conf_.output_dir.empty() ? "." : diag_conf_.output_dir;
  while (dir.size() > 1 && dir.back() == '/') {
    dir.pop_back();
  }
  const std::string ts_str = FormatTimestampForFilename(first_ts_ns);
  std::ostringstream oss;
  oss << dir << "/" << (preparation ? "prep_" : "") << diag_conf_.file_prefix << "_" << ts_str
      << "_s" << session_id << ".csv";
  diag_current_path_ = oss.str();
  diag_file_session_ = session_id;
  diag_file_start_ts_ns_ = first_ts_ns;
  diag_file_rows_ = 0;
  diag_file_capped_ = false;
  if (diag_logger_.Open(diag_current_path_, false, true)) {
    (void)diag_logger_.WriteTextLine(BuildDiagHeader(preparation));
    AIMRT_INFO("[PartyMimic][Diag] Started 50Hz CSV logging: {}", diag_current_path_);
  } else {
    AIMRT_ERROR("[PartyMimic][Diag] Failed to open CSV file: {}", diag_current_path_);
    // Mark session capped so we do not spam open errors on every 50 Hz frame.
    diag_file_capped_ = true;
  }
}

void PartyMimicController::CloseDiagSessionFile(const char* reason, bool keep_session_capped) {
  if (diag_file_session_ == 0) return;
  if (diag_logger_.IsOpen()) {
    (void)diag_logger_.Close();
    AIMRT_INFO("[PartyMimic][Diag] Closed CSV ({}): {} (rows={}, dropped={})", reason,
               diag_current_path_, diag_file_rows_,
               diag_dropped_count_.load(std::memory_order_relaxed));
  }
  if (keep_session_capped) {
    diag_file_capped_ = true;
    return;
  }
  diag_file_session_ = 0;
  diag_file_rows_ = 0;
  diag_file_capped_ = false;
}

void PartyMimicController::DrainDiagBuffer() {
  size_t r = diag_read_idx_.load(std::memory_order_relaxed);
  const size_t w = diag_write_idx_.load(std::memory_order_acquire);
  while (r != w) {
    const DiagFrame& f = diag_ring_[r];
    if (f.session_id != 0) {
      if (f.session_id != diag_file_session_) {
        OpenDiagSessionFile(f.session_id, f.timestamp_ns, f.preparation != nullptr);
      }
      if (diag_file_session_ == f.session_id && !diag_file_capped_) {
        const double elapsed_s =
            static_cast<double>(f.timestamp_ns - diag_file_start_ts_ns_) * 1e-9;
        if (!f.preparation && diag_conf_.max_duration_s > 0.0 && elapsed_s > diag_conf_.max_duration_s) {
          CloseDiagSessionFile("max_duration_reached", true);
        } else if (diag_logger_.IsOpen()) {
          (void)diag_logger_.WriteTextLine(FormatDiagRow(f));
          ++diag_file_rows_;
        }
      }
    }
    r = (r + 1) % kDiagRingCapacity;
    diag_read_idx_.store(r, std::memory_order_release);
  }
}

std::string PartyMimicController::BuildDiagHeader(bool preparation) const {
  std::ostringstream oss;
  oss << "timestamp_ns,loop_count,frame_idx,clip_start_frame,clip_end_frame,in_lead_in,"
         "fault_mode,lumbar_limit_hits,delta_yaw_deg,world_level_tilt_deg,"
         "raw_imu_qw,raw_imu_qx,raw_imu_qy,raw_imu_qz,"
         "raw_imu_roll_deg,raw_imu_pitch_deg,raw_imu_yaw_deg,"
         "raw_imu_wx,raw_imu_wy,raw_imu_wz,"
         "raw_imu_ax,raw_imu_ay,raw_imu_az,"
         "pelvis_qw,pelvis_qx,pelvis_qy,pelvis_qz,"
         "pelvis_roll_deg,pelvis_pitch_deg,pelvis_yaw_deg,"
         "pelvis_wx,pelvis_wy,pelvis_wz,"
         "motion_qw,motion_qx,motion_qy,motion_qz,"
         "g_bx,g_by,g_bz,"
         "ref_qw,ref_qx,ref_qy,ref_qz,"
         "ref_roll_deg,ref_pitch_deg,ref_yaw_deg,"
         "rel_roll_deg,rel_pitch_deg,rel_yaw_deg";
  for (const auto& jn : joint_names_) {
    oss << ",q_" << jn << ",qd_" << jn << ",ref_q_" << jn << ",act_" << jn << ",pos_des_" << jn
        << ",pub_pos_" << jn << ",pub_eff_" << jn << ",pub_kp_" << jn << ",pub_kd_" << jn;
  }
  if (preparation) oss << ",stage,imu_valid";
  else if (unified_conf_.enabled) {
    oss << ",unified_mode,unified_cmd_v,unified_gen_v,unified_est_vx,unified_est_vy";
  }
  return oss.str();
}

std::string PartyMimicController::FormatDiagRow(const DiagFrame& f) const {
  std::ostringstream oss;
  oss << std::fixed << std::setprecision(5);

  const auto raw_rpy = party_mimic::QuatToRpyDeg(f.raw_imu_q);
  const auto pel_rpy = party_mimic::QuatToRpyDeg(f.pelvis_q);
  const auto ref_rpy = party_mimic::QuatToRpyDeg(f.ref_q);
  const auto rel_rpy = party_mimic::RelativeQuatRpyDeg(f.motion_q, f.ref_q);

  oss << f.timestamp_ns << ',' << f.loop_count << ',' << f.frame_idx << ',' << f.clip_start_frame
      << ',' << f.clip_end_frame << ',' << f.in_lead_in << ',' << f.fault_mode << ','
      << f.lumbar_limit_hits << ',' << f.delta_yaw_deg << ',' << f.world_level_tilt_deg << ','
      << f.raw_imu_q[0] << ','
      << f.raw_imu_q[1] << ',' << f.raw_imu_q[2] << ',' << f.raw_imu_q[3] << ',' << raw_rpy[0]
      << ',' << raw_rpy[1] << ',' << raw_rpy[2] << ',' << f.raw_imu_w[0] << ',' << f.raw_imu_w[1]
      << ',' << f.raw_imu_w[2] << ',' << f.raw_imu_a[0] << ',' << f.raw_imu_a[1] << ','
      << f.raw_imu_a[2] << ',' << f.pelvis_q[0] << ',' << f.pelvis_q[1] << ',' << f.pelvis_q[2]
      << ',' << f.pelvis_q[3] << ',' << pel_rpy[0] << ',' << pel_rpy[1] << ',' << pel_rpy[2] << ','
      << f.pelvis_w[0] << ',' << f.pelvis_w[1] << ',' << f.pelvis_w[2] << ',' << f.motion_q[0]
      << ',' << f.motion_q[1] << ',' << f.motion_q[2] << ',' << f.motion_q[3] << ',' << f.g_b[0]
      << ',' << f.g_b[1] << ',' << f.g_b[2] << ',' << f.ref_q[0] << ',' << f.ref_q[1] << ','
      << f.ref_q[2] << ',' << f.ref_q[3] << ',' << ref_rpy[0] << ',' << ref_rpy[1] << ','
      << ref_rpy[2] << ',' << rel_rpy[0] << ',' << rel_rpy[1] << ',' << rel_rpy[2];

  for (int i = 0; i < f.num_joints; ++i) {
    const size_t ui = static_cast<size_t>(i);
    oss << ',' << f.q[ui] << ',' << f.qd[ui] << ',' << f.ref_q_j[ui] << ',' << f.act[ui] << ','
        << f.pos_des[ui] << ',' << f.pub_pos[ui] << ',' << f.pub_eff[ui] << ',' << f.pub_kp[ui]
        << ',' << f.pub_kd[ui];
  }
  if (f.preparation) oss << ',' << f.preparation << ',' << f.imu_valid;
  else if (unified_conf_.enabled) {
    oss << ',' << f.unified_mode << ',' << f.unified_cmd_v << ',' << f.unified_gen_v << ','
        << f.unified_est_vx << ',' << f.unified_est_vy;
  }
  return oss.str();
}

void PartyMimicController::CapturePreCmdDiagFrame() {
  if (!diag_conf_.enabled) return;
  const uint64_t sid = diag_active_session_.load(std::memory_order_acquire);
  if (sid == 0) return;

  DiagFrame& f = diag_staging_frame_;
  f.preparation = nullptr;
  f.session_id = sid;
  f.timestamp_ns = NowRealtimeNs();
  f.loop_count = loop_count_;
  f.fault_mode = static_cast<int32_t>(fault_mode_);
  f.lumbar_limit_hits = lumbar_limit_hit_count_;
  f.unified_mode = unified_conf_.enabled ? static_cast<int32_t>(locogen_.mode()) : 0;
  f.unified_cmd_v = unified_conf_.enabled ? locogen_.current_cmd() : 0.0;
  f.unified_gen_v = unified_conf_.enabled ? locogen_.current_gen_speed() : 0.0;
  f.unified_est_vx = unified_conf_.enabled ? unified_est_vel_w_[0] : 0.0;
  f.unified_est_vy = unified_conf_.enabled ? unified_est_vel_w_[1] : 0.0;
  f.world_level_tilt_deg = world_level_tilt_deg_;
  f.raw_imu_q = propri_.raw_imu_quat;
  f.raw_imu_w = propri_.raw_imu_gyro;
  f.raw_imu_a = propri_.raw_imu_accel;
  f.pelvis_q = propri_.base_quat_wxyz;
  f.pelvis_w = propri_.base_ang_vel;
  f.num_joints = num_joints_;

  const bool has_runtime = (runtime_.total_frames() > 0);
  if (has_runtime) {
    f.frame_idx = runtime_.frame_index();
    f.clip_start_frame = runtime_.clip_start_frame();
    f.clip_end_frame = runtime_.clip_end_frame();
    f.in_lead_in = runtime_.in_lead_in() ? 1 : 0;
    f.delta_yaw_deg = runtime_.delta_yaw_rad() * kRadToDeg;
    f.motion_q = runtime_.AlignQuatToMotionFrame(propri_.base_quat_wxyz);
    f.g_b = party_mimic::ProjectedGravityFromQuat(f.motion_q);
    f.ref_q = runtime_.current_ref_root_quat();
    const auto& ref_jq = runtime_.current_ref_joint_pos();
    for (int i = 0; i < num_joints_; ++i) {
      const size_t ui = static_cast<size_t>(i);
      f.q[ui] = propri_.joint_pos[ui];
      f.qd[ui] = propri_.joint_vel[ui];
      f.ref_q_j[ui] = ref_jq[ui];
      f.act[ui] = static_cast<double>(actions_[ui]);
    }
  } else {
    f.frame_idx = 0;
    f.clip_start_frame = 0;
    f.clip_end_frame = 0;
    f.in_lead_in = 1;
    f.delta_yaw_deg = 0.0;
    f.motion_q = propri_.base_quat_wxyz;
    f.g_b = party_mimic::ProjectedGravityFromQuat(f.motion_q);
    f.ref_q = {1.0, 0.0, 0.0, 0.0};
    for (int i = 0; i < num_joints_; ++i) {
      const size_t ui = static_cast<size_t>(i);
      f.q[ui] = propri_.joint_pos[ui];
      f.qd[ui] = propri_.joint_vel[ui];
      f.ref_q_j[ui] = 0.0;
      f.act[ui] = static_cast<double>(actions_[ui]);
    }
  }
  diag_pending_frame_ = true;
}

void PartyMimicController::EnqueuePendingDiagFrame(
    const my_ros2_proto::msg::JointCommand& joint_cmd,
    const std::array<double, kMaxDiagJoints>& pos_des_arr) {
  if (!diag_pending_frame_) return;
  diag_pending_frame_ = false;

  DiagFrame& f = diag_staging_frame_;
  for (int i = 0; i < num_joints_; ++i) {
    const size_t ui = static_cast<size_t>(i);
    f.pos_des[ui] = pos_des_arr[ui];
    f.pub_pos[ui] = joint_cmd.position[ui];
    f.pub_eff[ui] = joint_cmd.effort[ui];
    f.pub_kp[ui] = joint_cmd.stiffness[ui];
    f.pub_kd[ui] = joint_cmd.damping[ui];
  }

  PushDiagFrame(f);
}

void PartyMimicController::PushDiagFrame(const DiagFrame& f) {
  const size_t w = diag_write_idx_.load(std::memory_order_relaxed);
  const size_t next = (w + 1) % kDiagRingCapacity;
  if (next == diag_read_idx_.load(std::memory_order_acquire)) {
    diag_dropped_count_.fetch_add(1, std::memory_order_relaxed);
    return;
  }
  diag_ring_[w] = f;
  diag_write_idx_.store(next, std::memory_order_release);
}

void PartyMimicController::StepComplementaryFilter(const party_mimic::Vec3d& w_corr,
                                                   const party_mimic::Vec3d& raw_a, double dt_s) {
  if (!cf_initialized_ || !std::isfinite(dt_s) || dt_s <= 0.0) {
    return;
  }
  party_mimic::Vec3d w_eff = w_corr;
  const double an = std::sqrt(raw_a[0] * raw_a[0] + raw_a[1] * raw_a[1] + raw_a[2] * raw_a[2]);
  const double wn = std::sqrt(w_corr[0] * w_corr[0] + w_corr[1] * w_corr[1] + w_corr[2] * w_corr[2]);
  if (imu_conf_.cf_kp > 0.0 && std::isfinite(an) && an > 1e-3 && std::isfinite(wn)) {
    const double dev = std::abs(an - cf_g_ref_) / cf_g_ref_;
    double alpha_a = 0.0;
    if (dev <= imu_conf_.cf_acc_dev_low) {
      alpha_a = 1.0;
    } else if (dev < imu_conf_.cf_acc_dev_high) {
      alpha_a = (imu_conf_.cf_acc_dev_high - dev) /
                (imu_conf_.cf_acc_dev_high - imu_conf_.cf_acc_dev_low);
    }

    double alpha_w = 0.0;
    if (wn <= imu_conf_.cf_gyro_gate_low) {
      alpha_w = 1.0;
    } else if (wn < imu_conf_.cf_gyro_gate_high) {
      alpha_w = (imu_conf_.cf_gyro_gate_high - wn) /
                (imu_conf_.cf_gyro_gate_high - imu_conf_.cf_gyro_gate_low);
    }

    const double gain = imu_conf_.cf_kp * alpha_a * alpha_w;
    if (gain > 0.0) {
      // Predicted upward gravity in body frame: R(q_cf)^T * [0, 0, 1] = row 2 of R(q_cf).
      const party_mimic::Mat3d R = party_mimic::QuatToMat(q_cf_);
      const party_mimic::Vec3d v_pred{R[6], R[7], R[8]};
      const party_mimic::Vec3d v_meas{raw_a[0] / an, raw_a[1] / an, raw_a[2] / an};
      // Tilt error e = v_meas x v_pred (orthogonal to vertical -> zero world-yaw corruption).
      const party_mimic::Vec3d e{v_meas[1] * v_pred[2] - v_meas[2] * v_pred[1],
                                 v_meas[2] * v_pred[0] - v_meas[0] * v_pred[2],
                                 v_meas[0] * v_pred[1] - v_meas[1] * v_pred[0]};
      w_eff[0] += gain * e[0];
      w_eff[1] += gain * e[1];
      w_eff[2] += gain * e[2];
    }
  }

  const party_mimic::Vec4d dq =
      party_mimic::QuatExp({w_eff[0] * dt_s, w_eff[1] * dt_s, w_eff[2] * dt_s});
  q_cf_ = party_mimic::QuatNormalize(party_mimic::QuatMul(q_cf_, dq));
}

bool PartyMimicController::UpdateStateEstimation(bool apply_imu_filter, bool step_cf) {
  {
    std::shared_lock<std::shared_mutex> lock(joint_state_mutex_);
    for (int i = 0; i < num_joints_; ++i) {
      const size_t ui = static_cast<size_t>(i);
      propri_.joint_pos[ui] = joint_state_data_.position[ui];
      propri_.joint_vel[ui] = joint_state_data_.velocity[ui];
    }
  }

  party_mimic::Vec4d raw_q{};
  party_mimic::Vec3d raw_w{};
  party_mimic::Vec3d raw_a{};
  {
    std::shared_lock<std::shared_mutex> lock(imu_mutex_);
    raw_q = {imu_data_.orientation.w, imu_data_.orientation.x, imu_data_.orientation.y,
             imu_data_.orientation.z};
    raw_w = {imu_data_.angular_velocity.x, imu_data_.angular_velocity.y,
             imu_data_.angular_velocity.z};
    raw_a = {imu_data_.linear_acceleration.x, imu_data_.linear_acceleration.y,
             imu_data_.linear_acceleration.z};
  }
  propri_.raw_imu_accel = raw_a;
  propri_.raw_imu_gyro = raw_w;

  const auto& bias = apply_imu_filter ? effective_gyro_bias_ : imu_conf_.gyro_bias;
  for (size_t i = 0; i < 3; ++i) {
    raw_w[i] -= bias[i];
  }

  const double qnorm = std::sqrt(raw_q[0] * raw_q[0] + raw_q[1] * raw_q[1] + raw_q[2] * raw_q[2] +
                                 raw_q[3] * raw_q[3]);
  const bool w_finite =
      std::isfinite(raw_w[0]) && std::isfinite(raw_w[1]) && std::isfinite(raw_w[2]);
  if (!std::isfinite(qnorm) || qnorm < 0.5 || !w_finite) {
    propri_.raw_imu_quat = raw_q;
    propri_.imu_valid = false;
    return false;
  }
  for (size_t i = 0; i < 4; ++i) {
    raw_q[i] /= qnorm;
  }
  propri_.raw_imu_quat = raw_q;

  party_mimic::Vec4d corrected_q = raw_q;
  if (apply_imu_filter) {
    if (imu_conf_.use_complementary_filter && cf_initialized_) {
      if (step_cf) {
        const int64_t now_ns = NowSteadyNs();
        double dt_s = 0.001;
        if (cf_last_steady_ns_ > 0 && now_ns > cf_last_steady_ns_) {
          dt_s = std::clamp(static_cast<double>(now_ns - cf_last_steady_ns_) * 1e-9, 0.0002, 0.02);
        }
        cf_last_steady_ns_ = now_ns;
        StepComplementaryFilter(raw_w, raw_a, dt_s);
      }
      corrected_q = q_cf_;
    } else if (imu_conf_.auto_level_from_accel) {
      // Left-multiply world-frame leveling quaternion (body angular velocity raw_w stays invariant).
      corrected_q = party_mimic::QuatNormalize(party_mimic::QuatMul(q_world_level_, corrected_q));
    }
  }
  if (imu_conf_.has_mount_corr) {
    corrected_q =
        party_mimic::QuatNormalize(party_mimic::QuatMul(corrected_q, imu_conf_.q_mount_corr));
  }

  if (imu_conf_.use_torso_imu) {
    party_mimic::CompensateTorsoImuToPelvis(
        corrected_q, raw_w, propri_.joint_pos[static_cast<size_t>(lumbar_yaw_idx_)],
        propri_.joint_pos[static_cast<size_t>(lumbar_roll_idx_)],
        propri_.joint_pos[static_cast<size_t>(lumbar_pitch_idx_)],
        propri_.joint_vel[static_cast<size_t>(lumbar_yaw_idx_)],
        propri_.joint_vel[static_cast<size_t>(lumbar_roll_idx_)],
        propri_.joint_vel[static_cast<size_t>(lumbar_pitch_idx_)], propri_.base_quat_wxyz,
        propri_.base_ang_vel, imu_conf_.compensate_gyro);
  } else {
    propri_.base_quat_wxyz = corrected_q;
    propri_.base_ang_vel = raw_w;
  }
  propri_.imu_valid = true;
  return true;
}

void PartyMimicController::InitImuCalibrationFromStationary() {
  constexpr int64_t kMaxAgeNs = 10'000'000'000LL;  // 10 s freshness for settled stand window
  const int64_t now_ns = NowSteadyNs();
  party_mimic::Vec3d w_sum{0.0, 0.0, 0.0};
  party_mimic::Vec3d a_sum{0.0, 0.0, 0.0};
  party_mimic::Vec3d u_world_sum{0.0, 0.0, 0.0};
  int used = 0;
  double stand_elapsed_s = -1.0;
  {
    std::lock_guard<std::mutex> lock(calib_buf_mutex_);
    if (stand_enter_steady_ns_ > 0 && now_ns >= stand_enter_steady_ns_) {
      stand_elapsed_s = static_cast<double>(now_ns - stand_enter_steady_ns_) * 1e-9;
    }
    for (size_t i = 0; i < calib_buf_count_; ++i) {
      const auto& s = calib_buf_[i];
      if (now_ns - s.steady_ns <= kMaxAgeNs) {
        const double an = std::sqrt(s.raw_a[0] * s.raw_a[0] + s.raw_a[1] * s.raw_a[1] +
                                    s.raw_a[2] * s.raw_a[2]);
        if (an < 1e-3) continue;
        w_sum[0] += s.raw_w[0];
        w_sum[1] += s.raw_w[1];
        w_sum[2] += s.raw_w[2];
        a_sum[0] += s.raw_a[0];
        a_sum[1] += s.raw_a[1];
        a_sum[2] += s.raw_a[2];
        const party_mimic::Vec3d a_unit{s.raw_a[0] / an, s.raw_a[1] / an, s.raw_a[2] / an};
        const party_mimic::Vec3d u_w = party_mimic::RotateVecByQuat(s.raw_q, a_unit);
        u_world_sum[0] += u_w[0];
        u_world_sum[1] += u_w[1];
        u_world_sum[2] += u_w[2];
        ++used;
      }
    }
  }

  // 1) Auto gyro bias zeroing from settled stand samples
  effective_gyro_bias_ = imu_conf_.gyro_bias;
  bool gyro_zeroed = false;
  if (imu_conf_.auto_zero_gyro_bias) {
    if (used >= 20) {
      const party_mimic::Vec3d w_mean{w_sum[0] / used, w_sum[1] / used, w_sum[2] / used};
      const double bnorm = std::sqrt(w_mean[0] * w_mean[0] + w_mean[1] * w_mean[1] +
                                     w_mean[2] * w_mean[2]);
      if (std::isfinite(bnorm) && bnorm <= imu_conf_.auto_gyro_bias_max) {
        effective_gyro_bias_ = w_mean;
        gyro_zeroed = true;
      } else {
        AIMRT_WARN(
            "[PartyMimic] Auto gyro-zero rejected: |bias|={:.4f} > max={:.4f} rad/s (samples={}). "
            "Falling back to configured gyro_bias.",
            bnorm, imu_conf_.auto_gyro_bias_max, used);
      }
    } else {
      AIMRT_WARN(
          "[PartyMimic] Auto gyro-zero skipped: only {} settled stand samples (need >=20; "
          "stand_elapsed={:.2f}s). Falling back to configured gyro_bias.",
          used, stand_elapsed_s);
    }
  }

  // 2) Gravity reference & horizontal attitude initialization
  party_mimic::Vec3d a_mean{0.0, 0.0, 9.81};
  bool has_a_mean = false;
  if (used >= 5) {
    a_mean = {a_sum[0] / used, a_sum[1] / used, a_sum[2] / used};
    has_a_mean = true;
  } else {
    // Fallback to current frame-0 accel if robot entered dance before settling
    const double wx = propri_.raw_imu_gyro[0] - effective_gyro_bias_[0];
    const double wy = propri_.raw_imu_gyro[1] - effective_gyro_bias_[1];
    const double wz = propri_.raw_imu_gyro[2] - effective_gyro_bias_[2];
    const double wn = std::sqrt(wx * wx + wy * wy + wz * wz);
    const double ax = propri_.raw_imu_accel[0];
    const double ay = propri_.raw_imu_accel[1];
    const double az = propri_.raw_imu_accel[2];
    const double an = std::sqrt(ax * ax + ay * ay + az * az);
    if (std::isfinite(wn) && wn <= std::max(0.25, imu_conf_.auto_level_max_gyro) &&
        std::isfinite(an) && an >= 8.5 && an <= 11.2) {
      a_mean = {ax, ay, az};
      const party_mimic::Vec3d a_unit{ax / an, ay / an, az / an};
      u_world_sum = party_mimic::RotateVecByQuat(propri_.raw_imu_quat, a_unit);
      used = 1;
      has_a_mean = true;
    }
  }

  if (!has_a_mean) {
    q_world_level_ = {1.0, 0.0, 0.0, 0.0};
    world_level_tilt_deg_ = 0.0;
    world_level_samples_ = 0;
    cf_initialized_ = false;
    AIMRT_WARN(
        "[PartyMimic] Stationary IMU calibration skipped: no settled accel samples available "
        "(stand_elapsed={:.2f}s). Keeping raw IMU attitude.",
        stand_elapsed_s);
    return;
  }

  // Compute DCU world-frame tilt residual (used for diagnostics & non-CF fallback)
  double tilt_rad = 0.0;
  const party_mimic::Vec4d q_lvl = party_mimic::ComputeWorldLevelQuat(u_world_sum, &tilt_rad);
  if (imu_conf_.auto_level_max_tilt_rad > 0.0 && tilt_rad > imu_conf_.auto_level_max_tilt_rad) {
    q_world_level_ = {1.0, 0.0, 0.0, 0.0};
    world_level_tilt_deg_ = 0.0;
    world_level_samples_ = 0;
    cf_initialized_ = false;
    AIMRT_WARN(
        "[PartyMimic] Stationary IMU calibration rejected: DCU tilt residual={:.2f} deg > "
        "max_tilt={:.2f} deg (samples={}). Keeping raw IMU attitude.",
        tilt_rad * kRadToDeg, imu_conf_.auto_level_max_tilt_rad * kRadToDeg, used);
    return;
  }

  q_world_level_ = q_lvl;
  world_level_tilt_deg_ = tilt_rad * kRadToDeg;
  world_level_samples_ = used;

  if (imu_conf_.use_complementary_filter) {
    const double g_meas =
        std::sqrt(a_mean[0] * a_mean[0] + a_mean[1] * a_mean[1] + a_mean[2] * a_mean[2]);
    cf_g_ref_ = std::clamp(g_meas, 9.0, 10.6);
    // Exact gravity-aligned initial horizontal attitude (Roll/Pitch from settled accel, Yaw from DCU)
    const party_mimic::Vec4d q_tilt0 = party_mimic::ComputeWorldLevelQuat(a_mean);
    const double yaw_align =
        party_mimic::YawFromQuat(propri_.raw_imu_quat) - party_mimic::YawFromQuat(q_tilt0);
    q_cf_ =
        party_mimic::QuatNormalize(party_mimic::QuatMul(party_mimic::YawQuat(yaw_align), q_tilt0));
    cf_last_steady_ns_ = now_ns;
    cf_initialized_ = true;
  } else {
    cf_initialized_ = false;
  }

  AIMRT_INFO(
      "[PartyMimic] Post-settle stand calib (samples={}, stand_elapsed={:.2f}s): "
      "gyro_zero={} bias=({:+.5f},{:+.5f},{:+.5f}) rad/s | g_ref={:.3f} m/s^2 | "
      "dcu_tilt_err={:.2f} deg | cf_active={} (kp={:.2f})",
      used, stand_elapsed_s, gyro_zeroed, effective_gyro_bias_[0], effective_gyro_bias_[1],
      effective_gyro_bias_[2], cf_g_ref_, world_level_tilt_deg_, cf_initialized_, imu_conf_.cf_kp);
}

void PartyMimicController::Update() {
  if (is_first_frame_.load()) {
    const bool imu_ok = UpdateStateEstimation(/*apply_imu_filter=*/false, /*step_cf=*/false);
    if (!imu_ok) {
      if (fault_mode_ != FaultMode::kInvalidImuAtStart) {
        fault_mode_ = FaultMode::kInvalidImuAtStart;
        AIMRT_ERROR(
            "[PartyMimic] Refusing to start: invalid/zero IMU quaternion! Holding previous pose.");
        CapturePreCmdDiagFrame();
      }
      return;
    }

    if (imu_conf_.auto_level_from_accel || imu_conf_.auto_zero_gyro_bias ||
        imu_conf_.use_complementary_filter) {
      InitImuCalibrationFromStationary();
      (void)UpdateStateEstimation(/*apply_imu_filter=*/true, /*step_cf=*/false);
      const auto raw_rpy = party_mimic::QuatToRpyDeg(propri_.raw_imu_quat);
      const auto pel_rpy = party_mimic::QuatToRpyDeg(propri_.base_quat_wxyz);
      AIMRT_INFO(
          "[PartyMimic] Frame-0 attitude ready ({}): dcu_tilt_err={:.2f} deg (samples={}) | "
          "raw_rpy=({:+.2f},{:+.2f}) deg -> pelvis_rpy=({:+.2f},{:+.2f}) deg",
          cf_initialized_ ? "complementary_filter" : "world_auto_level", world_level_tilt_deg_,
          world_level_samples_, raw_rpy[0], raw_rpy[1], pel_rpy[0], pel_rpy[1]);
    } else {
      (void)UpdateStateEstimation(/*apply_imu_filter=*/true, /*step_cf=*/false);
    }

    // First-frame alignment + trajectory construction + history fill
    party_mimic::PartyMimicRuntime::ResetSummary summary;
    if (unified_conf_.enabled) {
      locogen_.Reset(/*init_cmd_v=*/0.0, /*init_phase=*/0.0);
      unified_window_ = locogen_.BuildWindow12();
      std::vector<party_mimic::VecXd> w_jq(party_mimic::kUnifiedWindowFrames);
      std::vector<party_mimic::Vec3d> w_rp(party_mimic::kUnifiedWindowFrames);
      std::vector<party_mimic::Vec4d> w_rq(party_mimic::kUnifiedWindowFrames);
      for (int k = 0; k < party_mimic::kUnifiedWindowFrames; ++k) {
        const auto& fr = unified_window_[static_cast<size_t>(k)];
        w_jq[static_cast<size_t>(k)].assign(fr.joint_pos.begin(), fr.joint_pos.end());
        w_rp[static_cast<size_t>(k)] = fr.root_pos;
        w_rq[static_cast<size_t>(k)] = fr.root_quat;
      }
      summary = runtime_.ResetStreaming(default_joint_pos_vec_, history_steps_, goal_frames_,
                                        align_cfg_.align_yaw, w_jq, w_rp, w_rq, propri_.joint_pos,
                                        propri_.joint_vel, propri_.base_ang_vel,
                                        propri_.base_quat_wxyz);
      vel_est_.Reset();
    } else {
      summary = runtime_.Reset(raw_clip_, default_joint_pos_vec_, history_steps_, goal_frames_,
                               align_cfg_, propri_.joint_pos, propri_.joint_vel,
                               propri_.base_ang_vel, propri_.base_quat_wxyz, return_stand_pos_);
    }

    for (int i = 0; i < num_joints_; ++i) {
      const size_t ui = static_cast<size_t>(i);
      if (lpf_conf_.paralle_list.find(joint_names_[ui]) == lpf_conf_.paralle_list.end()) {
        low_pass_filters_[ui].init(propri_.joint_pos[ui]);
      } else {
        low_pass_filters_[ui].init(0.0);
      }
    }

    AIMRT_INFO(
        "[PartyMimic] Aligned frame 0: delta_yaw={:.2f} deg, max|q_ref0-q_cur|={:.3f} rad, "
        "lead_in={}f ({:.2f}s), clip={}f ({:.2f}s), return={}f ({:.2f}s), total={}f",
        summary.delta_yaw_rad * kRadToDeg, summary.max_init_joint_diff_rad, summary.lead_in_frames,
        summary.lead_in_frames / kMotionFps, summary.clip_frames, summary.clip_frames / kMotionFps,
        summary.return_frames, summary.return_frames / kMotionFps, summary.total_frames);

    ComputeActions();
    CapturePreCmdDiagFrame();
    is_first_frame_.store(false);
    loop_count_ = 1;
    return;
  }

  const bool imu_ok = UpdateStateEstimation(/*apply_imu_filter=*/true, /*step_cf=*/true);

  if (fault_mode_ != FaultMode::kNone) {
    if (loop_count_ % step_conf_.decimation == 0) {
      CapturePreCmdDiagFrame();
    }
    ++loop_count_;
    return;
  }

  // Runtime lumbar hard-stop guard: consecutive ticks at measured pitch/roll limit -> zero torque
  if (lumbar_safety_conf_.enabled &&
      (!lumbar_safety_conf_.check_at_policy_rate || (loop_count_ % step_conf_.decimation == 0))) {
    const double q_pitch = propri_.joint_pos[static_cast<size_t>(lumbar_pitch_idx_)];
    const double q_roll = propri_.joint_pos[static_cast<size_t>(lumbar_roll_idx_)];
    const bool at_limit =
        (q_pitch <= lumbar_safety_conf_.pitch_min) || (q_pitch >= lumbar_safety_conf_.pitch_max) ||
        (q_roll <= lumbar_safety_conf_.roll_min) || (q_roll >= lumbar_safety_conf_.roll_max);
    if (at_limit) {
      ++lumbar_limit_hit_count_;
      if (lumbar_limit_hit_count_ >= lumbar_safety_conf_.consecutive_limit) {
        fault_mode_ = FaultMode::kLumbarLimitZeroTorque;
        AIMRT_ERROR(
            "[PartyMimic] Lumbar limit reached {} consecutive ticks! pitch={:.4f} [{:.3f},{:.3f}], "
            "roll={:.4f} [{:.3f},{:.3f}] at frame {}/{} -> ZERO TORQUE on all {} joints.",
            lumbar_limit_hit_count_, q_pitch, lumbar_safety_conf_.pitch_min,
            lumbar_safety_conf_.pitch_max, q_roll, lumbar_safety_conf_.roll_min,
            lumbar_safety_conf_.roll_max, runtime_.frame_index(), runtime_.total_frames(),
            num_joints_);
        CapturePreCmdDiagFrame();
        ++loop_count_;
        return;
      }
    } else {
      lumbar_limit_hit_count_ = 0;
    }
  }

  // Runtime tilt safety check
  if (imu_ok && imu_conf_.max_tilt_rad > 0.0) {
    const double tilt = party_mimic::TiltAngleFromQuat(propri_.base_quat_wxyz);
    if (tilt > imu_conf_.max_tilt_rad) {
      fault_mode_ = FaultMode::kTiltCutoff;
      AIMRT_ERROR(
          "[PartyMimic] Safety tilt cutoff triggered! tilt={:.1f} deg > limit={:.1f} deg at frame "
          "{}/{} -> switching to passive damping.",
          tilt * kRadToDeg, imu_conf_.max_tilt_rad * kRadToDeg, runtime_.frame_index(),
          runtime_.total_frames());
      CapturePreCmdDiagFrame();
      ++loop_count_;
      return;
    }
  }

  // 50 Hz policy tick (e.g., loop_count_ == 20, 40, 60... at 1000 Hz)
  if (loop_count_ % step_conf_.decimation == 0) {
    if (unified_conf_.enabled) {
      if (unified_dance_requested_.exchange(false, std::memory_order_acq_rel)) {
        if (locogen_.TriggerDance()) {
          AIMRT_INFO("[PartyMimic][Unified] Charleston dance triggered (step={}, cmd={:.2f} m/s).",
                     runtime_.frame_index(), locogen_.current_cmd());
        }
      }
      const double raw_cmd = unified_conf_.auto_script_enabled
                                 ? ComputeAutoScriptCommand(runtime_.frame_index() + 1)
                                 : ReadForwardCommand();
      (void)locogen_.Step(raw_cmd);
      unified_window_ = locogen_.BuildWindow12();
      std::vector<party_mimic::VecXd> w_jq(party_mimic::kUnifiedWindowFrames);
      std::vector<party_mimic::Vec3d> w_rp(party_mimic::kUnifiedWindowFrames);
      std::vector<party_mimic::Vec4d> w_rq(party_mimic::kUnifiedWindowFrames);
      for (int k = 0; k < party_mimic::kUnifiedWindowFrames; ++k) {
        const auto& fr = unified_window_[static_cast<size_t>(k)];
        w_jq[static_cast<size_t>(k)].assign(fr.joint_pos.begin(), fr.joint_pos.end());
        w_rp[static_cast<size_t>(k)] = fr.root_pos;
        w_rq[static_cast<size_t>(k)] = fr.root_quat;
      }
      // IMPORTANT: feed raw ONNX actions_ (never C7-modified targets) into actor history!
      runtime_.ActAndUpdateWindow(actions_, w_jq, w_rp, w_rq);
    } else {
      runtime_.ActAndAdvance(actions_);
    }
    runtime_.Observe(propri_.joint_pos, propri_.joint_vel, propri_.base_ang_vel,
                     propri_.base_quat_wxyz);
    ComputeActions();
    CapturePreCmdDiagFrame();

    if (!unified_conf_.enabled) {
      if (!logged_clip_start_ && !runtime_.in_lead_in()) {
        logged_clip_start_ = true;
        AIMRT_INFO("[PartyMimic] Lead-in complete -> playing reference clip frame 0 (eff frame {}).",
                   runtime_.frame_index());
      }
      if (!logged_clip_finish_ && runtime_.clip_finished()) {
        logged_clip_finish_ = true;
        AIMRT_INFO("[PartyMimic] Reference clip finished at eff frame {}/{}.",
                   runtime_.frame_index(), runtime_.total_frames());
      }
    }
  }
  ++loop_count_;
}

void PartyMimicController::ComputeActions() {
  runtime_.FillOnnxInputs(buf_proprio_, buf_root_quat_hist_, buf_ref_joint_pos_, buf_ref_root_);

  const size_t n_in = input_names_.size();
  std::vector<Ort::Value> input_tensors;
  input_tensors.reserve(n_in);
  for (size_t i = 0; i < n_in; ++i) {
    const int idx = static_cast<int>(i);
    std::vector<float>* buf = nullptr;
    if (idx == idx_in_proprio_) buf = &buf_proprio_;
    else if (idx == idx_in_root_quat_hist_) buf = &buf_root_quat_hist_;
    else if (idx == idx_in_ref_joint_pos_) buf = &buf_ref_joint_pos_;
    else if (idx == idx_in_ref_root_) buf = &buf_ref_root_;
    else {
      throw std::runtime_error("PartyMimicController: unexpected ONNX input " +
                               input_name_storage_[i]);
    }
    input_tensors.push_back(Ort::Value::CreateTensor<float>(
        memory_info_, buf->data(), buf->size(), input_shapes_[i].data(), input_shapes_[i].size()));
  }

  std::vector<Ort::Value> output_values =
      session_ptr_->Run(Ort::RunOptions{}, input_names_.data(), input_tensors.data(), n_in,
                        output_names_.data(), output_names_.size());

  const float* out_ptr =
      output_values[static_cast<size_t>(idx_out_action_)].GetTensorData<float>();
  const float clip = static_cast<float>(onnx_conf_.actions_clip);
  for (int i = 0; i < num_joints_; ++i) {
    float a = out_ptr[i];
    if (!std::isfinite(a)) a = 0.0f;
    actions_[static_cast<size_t>(i)] = std::clamp(a, -clip, clip);
  }

  // Compute PD target_q (apply C7 + zero-cmd hip brake in unified mode without altering actions_)
  if (unified_conf_.enabled && num_joints_ == party_mimic::kUnifiedJoints) {
    std::array<double, party_mimic::kUnifiedJoints> raw_target{};
    std::array<double, party_mimic::kUnifiedJoints> q_arr{};
    std::array<double, party_mimic::kUnifiedJoints> qd_arr{};
    for (int i = 0; i < party_mimic::kUnifiedJoints; ++i) {
      const size_t ui = static_cast<size_t>(i);
      raw_target[ui] = static_cast<double>(actions_[ui]) * action_scale_(i) +
                       joint_conf_.init_state(i);
      q_arr[ui] = propri_.joint_pos[ui];
      qd_arr[ui] = propri_.joint_vel[ui];
    }
    const party_mimic::Vec4d q_motion = runtime_.AlignQuatToMotionFrame(propri_.base_quat_wxyz);
    const auto fk =
        party_mimic::ComputeF1LegFootKinematics(q_motion, propri_.base_ang_vel, q_arr, qd_arr);
    unified_est_vel_w_ = vel_est_.Update(fk, 1.0 / kMotionFps, unified_conf_.vel_filter_tau_s,
                                         unified_conf_.vel_contact_height_scale);
    applied_target_q_ = party_mimic::ApplyC7ResidualControl(
        raw_target, q_arr, qd_arr, fk, unified_est_vel_w_, unified_window_, locogen_.current_cmd(),
        locogen_.current_amp(), locogen_.mode(), unified_conf_.c7);
  } else {
    for (int i = 0; i < num_joints_ && i < party_mimic::kUnifiedJoints; ++i) {
      const size_t ui = static_cast<size_t>(i);
      applied_target_q_[ui] = static_cast<double>(actions_[ui]) * action_scale_(i) +
                              joint_conf_.init_state(i);
    }
  }
}

my_ros2_proto::msg::JointCommand PartyMimicController::GetJointCmdData() {
  my_ros2_proto::msg::JointCommand joint_cmd;
  joint_cmd.name = joint_names_;
  joint_cmd.position.resize(joint_names_.size(), 0.0);
  joint_cmd.velocity.resize(joint_names_.size(), 0.0);
  joint_cmd.effort.resize(joint_names_.size(), 0.0);
  joint_cmd.stiffness.resize(joint_names_.size(), 0.0);
  joint_cmd.damping.resize(joint_names_.size(), 0.0);

  std::array<double, kMaxDiagJoints> pos_des_arr{};

  // Fault fallback 1: invalid IMU at start -> hold previous command safely
  if (fault_mode_ == FaultMode::kInvalidImuAtStart) {
    for (int i = 0; i < num_joints_; ++i) {
      const size_t ui = static_cast<size_t>(i);
      if (has_handover_) {
        joint_cmd.position[ui] = handover_start_pos_[ui];
        joint_cmd.stiffness[ui] = handover_start_kp_[ui];
        joint_cmd.damping[ui] = handover_start_kd_[ui];
        joint_cmd.effort[ui] = handover_start_effort_[ui];
      } else {
        joint_cmd.position[ui] = propri_.joint_pos[ui];
        joint_cmd.stiffness[ui] = 0.0;
        joint_cmd.damping[ui] = joint_conf_.damping(i);
        joint_cmd.effort[ui] = 0.0;
      }
      pos_des_arr[ui] = joint_cmd.position[ui];
    }
    EnqueuePendingDiagFrame(joint_cmd, pos_des_arr);
    return joint_cmd;
  }

  // Fault fallback 2: tilt cutoff -> passive damping (kp=0)
  if (fault_mode_ == FaultMode::kTiltCutoff) {
    for (int i = 0; i < num_joints_; ++i) {
      const size_t ui = static_cast<size_t>(i);
      const bool is_parallel =
          lpf_conf_.paralle_list.find(joint_names_[ui]) != lpf_conf_.paralle_list.end();
      if (is_parallel) {
        joint_cmd.position[ui] = 0.0;
        joint_cmd.effort[ui] = -joint_conf_.damping(i) * propri_.joint_vel[ui];
        joint_cmd.stiffness[ui] = 0.0;
        joint_cmd.damping[ui] = 0.0;
      } else {
        joint_cmd.position[ui] = propri_.joint_pos[ui];
        joint_cmd.effort[ui] = 0.0;
        joint_cmd.stiffness[ui] = 0.0;
        joint_cmd.damping[ui] = joint_conf_.damping(i);
      }
      pos_des_arr[ui] = joint_cmd.position[ui];
    }
    EnqueuePendingDiagFrame(joint_cmd, pos_des_arr);
    return joint_cmd;
  }

  // Fault fallback 3: lumbar consecutive limit reached -> zero torque on all joints
  if (fault_mode_ == FaultMode::kLumbarLimitZeroTorque) {
    EnqueuePendingDiagFrame(joint_cmd, pos_des_arr);
    return joint_cmd;
  }

  // Handover blend factor w in (0, 1]
  double w = 1.0;
  if (has_handover_ && handover_step_count_ < handover_steps_total_) {
    ++handover_step_count_;
    w = static_cast<double>(handover_step_count_) / static_cast<double>(handover_steps_total_);
    w = std::clamp(w, 0.0, 1.0);
  }

  for (int i = 0; i < num_joints_; ++i) {
    const size_t ui = static_cast<size_t>(i);
    double pos_des =
        (i < party_mimic::kUnifiedJoints)
            ? applied_target_q_[ui]
            : (static_cast<double>(actions_[ui]) * action_scale_(i) + joint_conf_.init_state(i));
    if (has_joint_limits_) {
      pos_des = std::clamp(pos_des, joint_pos_min_(i), joint_pos_max_(i));
    }
    pos_des_arr[ui] = pos_des;

    const double kp = joint_conf_.stiffness(i);
    const double kd = joint_conf_.damping(i);
    const bool is_parallel =
        lpf_conf_.paralle_list.find(joint_names_[ui]) != lpf_conf_.paralle_list.end();

    if (!is_parallel) {
      double pos_out = pos_des;
      if (lpf_conf_.enabled) {
        low_pass_filters_[ui].input(pos_des);
        pos_out = low_pass_filters_[ui].output();
      }
      if (w < 1.0) {
        joint_cmd.position[ui] = (1.0 - w) * handover_start_pos_[ui] + w * pos_out;
        joint_cmd.effort[ui] = (1.0 - w) * handover_start_effort_[ui];
        joint_cmd.stiffness[ui] = (1.0 - w) * handover_start_kp_[ui] + w * kp;
        joint_cmd.damping[ui] = (1.0 - w) * handover_start_kd_[ui] + w * kd;
      } else {
        joint_cmd.position[ui] = pos_out;
        joint_cmd.effort[ui] = 0.0;
        joint_cmd.stiffness[ui] = kp;
        joint_cmd.damping[ui] = kd;
      }
    } else {
      double tau_des = kp * (pos_des - propri_.joint_pos[ui]) + kd * (0.0 - propri_.joint_vel[ui]);
      double tau_out = tau_des;
      if (lpf_conf_.enabled) {
        low_pass_filters_[ui].input(tau_des);
        tau_out = low_pass_filters_[ui].output();
      }
      if (w < 1.0) {
        // Keep previous position valid while ramping prev_kp -> 0 so AnkleParallelTransmission IK
        // stays valid and smoothly hands over from position MIT mode to joint-torque mode.
        joint_cmd.position[ui] = handover_start_pos_[ui];
        joint_cmd.effort[ui] = (1.0 - w) * handover_start_effort_[ui] + w * tau_out;
        joint_cmd.stiffness[ui] = (1.0 - w) * handover_start_kp_[ui];
        joint_cmd.damping[ui] = (1.0 - w) * handover_start_kd_[ui];
      } else {
        joint_cmd.position[ui] = 0.0;
        joint_cmd.effort[ui] = tau_out;
        joint_cmd.stiffness[ui] = 0.0;
        joint_cmd.damping[ui] = 0.0;
      }
    }
  }
  if (ankle_safety_conf_.enabled) {
    const std::array<std::pair<int, int>, 2> pairs{
        {{left_ankle_pitch_idx_, left_ankle_roll_idx_},
         {right_ankle_pitch_idx_, right_ankle_roll_idx_}}};
    for (const auto& [ip, ir] : pairs) {
      const size_t up = static_cast<size_t>(ip);
      const size_t ur = static_cast<size_t>(ir);
      party_mimic::ApplyAnkleDiamondGuard(
          propri_.joint_pos[up], propri_.joint_pos[ur], propri_.joint_vel[up],
          propri_.joint_vel[ur], ankle_safety_conf_.roll_coef, ankle_safety_conf_.lo_soft,
          ankle_safety_conf_.hi_soft, ankle_safety_conf_.lo_hard, ankle_safety_conf_.hi_hard,
          ankle_safety_conf_.k_wall, ankle_safety_conf_.d_wall, joint_cmd.effort[up],
          joint_cmd.effort[ur]);
    }
  }
  EnqueuePendingDiagFrame(joint_cmd, pos_des_arr);
  return joint_cmd;
}

}  // namespace xyber_x1_infer::rl_control_module
