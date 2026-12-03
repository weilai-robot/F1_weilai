#pragma once

#include <onnxruntime/onnxruntime_cxx_api.h>

#include <atomic>
#include <memory>
#include <set>
#include <string>
#include <unordered_map>
#include <vector>

#include "control_module/controller_base.h"
#include "control_module/party_mimic_motion.h"

namespace xyber_x1_infer::rl_control_module {

class PartyMimicController : public ControllerBase {
 public:
  explicit PartyMimicController(bool use_sim_handles);
  ~PartyMimicController() override = default;

  void Init(const YAML::Node& cfg_node) override;
  void RestartController() override;
  void SetTransitionStartCommand(const my_ros2_proto::msg::JointCommand& prev_cmd,
                                 int32_t control_freq) override;

  void Update() override;
  my_ros2_proto::msg::JointCommand GetJointCmdData() override;

 private:
  void LoadModel();
  bool UpdateStateEstimation();
  void ComputeActions();

  struct StepConf {
    int decimation = 20;
    double handover_duration_s = 0.2;
  } step_conf_;

  struct ImuConf {
    bool use_torso_imu = false;  // true: body DCU IMU -> lumbar FK to pelvis; false: pelvis IMU
    party_mimic::Vec3d gyro_bias{0.0, 0.0, 0.0};
    double max_tilt_rad = 0.85;  // >0 enables safety tilt cutoff
  } imu_conf_;

  struct LumbarSafetyConf {
    bool enabled = false;
    double pitch_min = -0.232;
    double pitch_max = 0.789;
    double roll_min = -0.323;
    double roll_max = 0.297;
    int consecutive_limit = 10;
    bool check_at_policy_rate = false;  // false: 1000Hz tick; true: 50Hz policy tick
  } lumbar_safety_conf_;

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
};

}  // namespace xyber_x1_infer::rl_control_module
