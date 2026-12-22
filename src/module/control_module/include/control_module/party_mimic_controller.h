#pragma once

#include <onnxruntime/onnxruntime_cxx_api.h>

#include <array>
#include <atomic>
#include <cstdint>
#include <map>
#include <memory>
#include <mutex>
#include <set>
#include <string>
#include <thread>
#include <unordered_map>
#include <vector>

#include "control_module/controller_base.h"
#include "control_module/data_file_logger.h"
#include "control_module/party_mimic_motion.h"
#include "control_module/party_mimic_unified.h"

namespace xyber_x1_infer::rl_control_module {

class PartyMimicController : public ControllerBase {
 public:
  explicit PartyMimicController(bool use_sim_handles);
  ~PartyMimicController() override;

  void Init(const YAML::Node& cfg_node) override;
  void RestartController() override;
  void SetTransitionStartCommand(const my_ros2_proto::msg::JointCommand& prev_cmd,
                                 int32_t control_freq) override;
  void SetLoggingActive(bool active) override;
  void SetDiagState(const std::string& state, bool active);
  void RecordPreparation(const my_ros2_proto::msg::JointCommand& cmd,
                         const std::unordered_map<std::string, int>& indices,
                         const std::map<std::string, double>& offsets);
  void StopLoggingWorker() override;
  void SetCmdData(const geometry_msgs::msg::Twist joy_data) override;
  void SetImuData(const sensor_msgs::msg::Imu imu_data) override;
  bool TriggerUnifiedDance();
  bool is_unified_mode() const { return unified_conf_.enabled; }

  void Update() override;
  my_ros2_proto::msg::JointCommand GetJointCmdData() override;

 private:
  static constexpr size_t kMaxDiagJoints = 32;
  static constexpr size_t kDiagRingCapacity = 256;   // ~5.1 s @ 50 Hz, zero-alloc on RT thread
  static constexpr size_t kCalibBufCapacity = 200;   // 200 settled stationary frames in stand mode

  struct CalibSample {
    int64_t steady_ns = 0;
    party_mimic::Vec3d raw_w{0.0, 0.0, 0.0};
    party_mimic::Vec3d raw_a{0.0, 0.0, 9.81};
    party_mimic::Vec4d raw_q{1.0, 0.0, 0.0, 0.0};
  };

  struct DiagFrame {
    const char* preparation = nullptr;  // literal only, safe across worker handoff
    bool imu_valid = false;
    uint64_t session_id = 0;
    int64_t timestamp_ns = 0;
    int64_t loop_count = 0;
    int32_t frame_idx = 0;
    int32_t clip_start_frame = 0;
    int32_t clip_end_frame = 0;
    int32_t in_lead_in = 0;
    int32_t fault_mode = 0;
    int32_t lumbar_limit_hits = 0;
    int32_t unified_mode = 0;
    double unified_cmd_v = 0.0;
    double unified_gen_v = 0.0;
    double unified_est_vx = 0.0;
    double unified_est_vy = 0.0;
    double delta_yaw_deg = 0.0;
    double world_level_tilt_deg = 0.0;

    party_mimic::Vec4d raw_imu_q{1.0, 0.0, 0.0, 0.0};
    party_mimic::Vec3d raw_imu_w{0.0, 0.0, 0.0};
    party_mimic::Vec3d raw_imu_a{0.0, 0.0, 0.0};
    party_mimic::Vec4d pelvis_q{1.0, 0.0, 0.0, 0.0};
    party_mimic::Vec3d pelvis_w{0.0, 0.0, 0.0};
    party_mimic::Vec4d motion_q{1.0, 0.0, 0.0, 0.0};
    party_mimic::Vec3d g_b{0.0, 0.0, -1.0};
    party_mimic::Vec4d ref_q{1.0, 0.0, 0.0, 0.0};

    int32_t num_joints = 0;
    std::array<double, kMaxDiagJoints> q{};
    std::array<double, kMaxDiagJoints> qd{};
    std::array<double, kMaxDiagJoints> ref_q_j{};
    std::array<double, kMaxDiagJoints> act{};
    std::array<double, kMaxDiagJoints> pos_des{};
    std::array<double, kMaxDiagJoints> pub_pos{};
    std::array<double, kMaxDiagJoints> pub_eff{};
    std::array<double, kMaxDiagJoints> pub_kp{};
    std::array<double, kMaxDiagJoints> pub_kd{};
  };

  void LoadModel();
  void LoadUnifiedLocoGenModel(const std::string& harmonics_yaml);
  double ReadForwardCommand() const;
  double ComputeAutoScriptCommand(int step_idx);
  bool UpdateStateEstimation(bool apply_imu_filter = true, bool step_cf = false);
  void InitImuCalibrationFromStationary();
  void StepComplementaryFilter(const party_mimic::Vec3d& w_corr, const party_mimic::Vec3d& raw_a,
                               double dt_s);
  void ComputeActions();

  void StartLoggingWorker();
  void LoggingWorkerLoop();
  void DrainDiagBuffer();
  void PushDiagFrame(const DiagFrame& f);
  void CapturePreCmdDiagFrame();
  void EnqueuePendingDiagFrame(const my_ros2_proto::msg::JointCommand& joint_cmd,
                               const std::array<double, kMaxDiagJoints>& pos_des_arr);
  void OpenDiagSessionFile(uint64_t session_id, int64_t first_ts_ns, bool preparation);
  void CloseDiagSessionFile(const char* reason, bool keep_session_capped = false);
  std::string BuildDiagHeader(bool preparation) const;
  std::string FormatDiagRow(const DiagFrame& f) const;

  struct StepConf {
    int decimation = 20;
    double handover_duration_s = 0.2;
  } step_conf_;

  struct ImuConf {
    bool use_torso_imu = false;  // true: body DCU IMU -> lumbar FK to pelvis; false: pelvis IMU
    bool compensate_gyro = true; // subtract lumbar relative angular velocity from torso gyro
    bool auto_level_from_accel = false;     // align world +Z to stationary gravity on entry
    bool auto_zero_gyro_bias = false;       // estimate gyro bias from settled stand window
    double auto_gyro_bias_max = 0.08;       // rad/s safety cap for auto gyro bias (~4.6 deg/s)
    bool use_complementary_filter = false;  // gyro + accel-gated SO(3) tilt filter (replaces DCU R/P)
    double cf_kp = 0.25;                    // rad/s gentle tilt correction gain (tau ~ 4s)
    double cf_acc_dev_low = 0.05;           // |a|-g_ref relative deviation full-trust threshold
    double cf_acc_dev_high = 0.20;          // |a|-g_ref relative deviation zero-trust cutoff
    double cf_gyro_gate_low = 0.5;          // rad/s gyro norm full-trust threshold
    double cf_gyro_gate_high = 1.5;         // rad/s gyro norm zero-trust cutoff
    double stand_settle_delay_s = 2.0;      // ignore zero->stand transition wobble before sampling
    int stand_quiet_streak_samples = 300;   // consecutive quiet samples required before buffering 200
    double auto_level_max_tilt_rad = 0.35;  // ~20 deg safety cap for auto-level
    double auto_level_max_gyro = 0.08;      // rad/s stationary gate (accommodates +-0.03 gyro bias)
    party_mimic::Vec3d mount_rpy_deg{0.0, 0.0, 0.0};  // optional static mounting bias correction
    party_mimic::Vec4d q_mount_corr{1.0, 0.0, 0.0, 0.0};
    bool has_mount_corr = false;
    party_mimic::Vec3d gyro_bias{0.0, 0.0, 0.0};
    double max_tilt_rad = 0.85;  // >0 enables safety tilt cutoff
  } imu_conf_;

  struct LumbarSafetyConf {
    bool enabled = false;
    double pitch_min = -0.16;
    double pitch_max = 0.65;
    double roll_min = -0.28;
    double roll_max = 0.28;
    int consecutive_limit = 10;
    bool check_at_policy_rate = false;  // false: 1000Hz tick; true: 50Hz policy tick
  } lumbar_safety_conf_;

  struct AnkleSafetyConf {
    bool enabled = false;
    double roll_coef = 0.68;  // F1 ankle_trans_f1_new.yaml diamond slope (err <= 0.8 deg)
    double lo_soft = -0.49;   // passthrough inside [lo_soft, hi_soft]
    double hi_soft = 0.53;
    double lo_hard = -0.53;   // full outward torque cutoff (0.02-0.03 rad inside [-0.55, +0.59] FK)
    double hi_hard = 0.57;
    double k_wall = 120.0;    // N*m/rad restorative stiffness outside soft boundary
    double d_wall = 6.0;      // N*m*s/rad outward-velocity damping outside soft boundary
  } ankle_safety_conf_;

  struct DiagConf {
    bool enabled = false;
    bool record_preparation = true;
    std::string output_dir = "./log";
    std::string file_prefix = "pm_diag";
    double max_duration_s = 30.0;  // <= 0 means unlimited
  } diag_conf_;

  struct UnifiedConf {
    bool enabled = false;
    std::string harmonics_file;
    double cmd_vel_scale = 1.0;        // maps joystick linear.x -> forward speed m/s
    double cmd_timeout_s = 0.3;        // >0: snap cmd to 0 if no /cmd_vel_limiter received within timeout
    // Optional built-in deterministic speed script (runs automatically on entering pm_unified)
    bool auto_script_enabled = false;
    double auto_handover_s = 0.20;
    double auto_start_speed = 0.50;
    double auto_start_hold_s = 0.70;
    double auto_accel_end_s = 2.00;
    double auto_target_speed = 0.80;
    double auto_cruise_s = 2.00;
    double vel_filter_tau_s = 0.06;    // kinematic stance velocity LPF time constant
    double vel_contact_height_scale = 0.015;
    party_mimic::UnifiedLocoGenConfig locogen;
    party_mimic::C7ControlConfig c7;
  } unified_conf_;

  struct OnnxConf {
    std::string policy_file;
    std::string motion_file;
    double actions_clip = 100.0;
    int inter_op_threads = 1;
    int intra_op_threads = 1;
  } onnx_conf_;

  struct LPFConf {
    bool enabled = false;
    double wc = 100.0;
    double ts = 0.001;
    std::set<std::string> paralle_list;
  } lpf_conf_;

  party_mimic::AlignConfig align_cfg_;
  party_mimic::MotionClip raw_clip_;
  party_mimic::PartyMimicRuntime runtime_;

  // Unified walk + run + Charleston runtime state (active when unified_conf_.enabled == true)
  party_mimic::UnifiedLocoGenModel unified_model_;
  party_mimic::UnifiedLocoGen locogen_;
  party_mimic::KinematicBaseVelEstimator vel_est_;
  std::array<party_mimic::UnifiedRefFrame, party_mimic::kUnifiedWindowFrames> unified_window_{};
  std::array<double, party_mimic::kUnifiedJoints> applied_target_q_{};
  std::atomic_bool unified_dance_requested_{false};
  std::atomic<int64_t> last_cmd_steady_ns_{0};
  int auto_script_phase_ = -1;
  party_mimic::Vec3d unified_est_vel_w_{0.0, 0.0, 0.0};

  // Per-joint configuration vectors (in joint_names_ order, length J)
  party_mimic::VecXd default_joint_pos_vec_;
  party_mimic::VecXd return_stand_pos_;
  vector_t action_scale_;
  bool has_joint_limits_ = false;
  vector_t joint_pos_min_;
  vector_t joint_pos_max_;

  // Lumbar indices inside joint_names_ for torso->pelvis IMU compensation
  int lumbar_yaw_idx_ = -1;
  int lumbar_roll_idx_ = -1;
  int lumbar_pitch_idx_ = -1;
  // Parallel ankle indices for F1 diamond FK boundary soft guard
  int left_ankle_pitch_idx_ = -1;
  int left_ankle_roll_idx_ = -1;
  int right_ankle_pitch_idx_ = -1;
  int right_ankle_roll_idx_ = -1;

  // ONNX Runtime state
  std::unique_ptr<Ort::Env> onnx_env_;
  std::unique_ptr<Ort::Session> session_ptr_;
  Ort::MemoryInfo memory_info_;
  std::vector<std::string> input_name_storage_;
  std::vector<std::string> output_name_storage_;
  std::vector<const char*> input_names_;
  std::vector<const char*> output_names_;
  std::vector<std::vector<int64_t>> input_shapes_;
  int idx_in_proprio_ = -1;
  int idx_in_root_quat_hist_ = -1;
  int idx_in_ref_joint_pos_ = -1;
  int idx_in_ref_root_ = -1;
  int idx_out_action_ = -1;
  int num_joints_ = 0;
  int history_steps_ = 0;
  int goal_frames_ = 0;

  // Working tensors
  std::vector<float> buf_proprio_;
  std::vector<float> buf_root_quat_hist_;
  std::vector<float> buf_ref_joint_pos_;
  std::vector<float> buf_ref_root_;
  std::vector<float> actions_;

  // Latest proprioception
  struct ProprioState {
    party_mimic::VecXd joint_pos;
    party_mimic::VecXd joint_vel;
    party_mimic::Vec4d raw_imu_quat{1.0, 0.0, 0.0, 0.0};
    party_mimic::Vec3d raw_imu_gyro{0.0, 0.0, 0.0};
    party_mimic::Vec3d raw_imu_accel{0.0, 0.0, 0.0};
    party_mimic::Vec3d base_ang_vel{0.0, 0.0, 0.0};
    party_mimic::Vec4d base_quat_wxyz{1.0, 0.0, 0.0, 0.0};
    bool imu_valid = false;
  } propri_;

  // Handover transition from previous controller command
  bool has_handover_ = false;
  int handover_steps_total_ = 0;
  int handover_step_count_ = 0;
  std::vector<double> handover_start_pos_;
  std::vector<double> handover_start_kp_;
  std::vector<double> handover_start_kd_;
  std::vector<double> handover_start_effort_;

  // Safety & lifecycle
  enum class FaultMode {
    kNone = 0,
    kInvalidImuAtStart,      // Hold previous command without starting policy
    kTiltCutoff,             // Passive damped stop
    kLumbarLimitZeroTorque,  // Zero torque (kp=0, kd=0, effort=0) on all joints
  };
  FaultMode fault_mode_ = FaultMode::kNone;
  int lumbar_limit_hit_count_ = 0;
  bool logged_clip_start_ = false;
  bool logged_clip_finish_ = false;

  int64_t loop_count_ = 0;
  std::vector<digital_lp_filter<double>> low_pass_filters_;
  std::atomic_bool is_first_frame_{true};

  // Post-settle stationary IMU calibration buffer (gyro zeroing + horizontal gravity init)
  std::mutex calib_buf_mutex_;
  std::array<CalibSample, kCalibBufCapacity> calib_buf_{};
  size_t calib_buf_head_ = 0;
  size_t calib_buf_count_ = 0;
  bool seen_system_state_ = false;
  bool in_stand_mode_ = false;
  int64_t stand_enter_steady_ns_ = 0;
  int calib_quiet_streak_ = 0;
  bool has_prev_calib_imu_ = false;
  party_mimic::Vec3d prev_calib_w_{0.0, 0.0, 0.0};
  party_mimic::Vec3d prev_calib_a_{0.0, 0.0, 9.81};

  // Active calibration & complementary filter state (touched on RT control thread)
  party_mimic::Vec3d effective_gyro_bias_{0.0, 0.0, 0.0};
  party_mimic::Vec4d q_world_level_{1.0, 0.0, 0.0, 0.0};
  double world_level_tilt_deg_ = 0.0;
  int world_level_samples_ = 0;
  bool cf_initialized_ = false;
  party_mimic::Vec4d q_cf_{1.0, 0.0, 0.0, 0.0};
  double cf_g_ref_ = 9.81;
  int64_t cf_last_steady_ns_ = 0;

  // Non-blocking background diagnostic CSV writer (SPSC ring buffer)
  std::array<DiagFrame, kDiagRingCapacity> diag_ring_{};
  std::atomic<size_t> diag_write_idx_{0};
  std::atomic<size_t> diag_read_idx_{0};
  std::atomic<uint64_t> diag_dropped_count_{0};
  std::atomic<uint64_t> diag_active_session_{0};
  uint64_t diag_next_session_{0};
  const char* prep_state_ = nullptr;
  int64_t prep_tick_ = 0;
  bool diag_pending_frame_{false};
  DiagFrame diag_staging_frame_{};

  std::atomic_bool diag_worker_started_{false};
  std::atomic_bool diag_worker_running_{false};
  std::thread diag_worker_thread_;
  DataFileLogger diag_logger_;
  uint64_t diag_file_session_{0};
  int64_t diag_file_start_ts_ns_{0};
  uint64_t diag_file_rows_{0};
  bool diag_file_capped_{false};
  std::string diag_current_path_;
};

}  // namespace xyber_x1_infer::rl_control_module
