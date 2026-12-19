#pragma once

#include <array>
#include <cstddef>
#include <string>
#include <vector>

namespace xyber_x1_infer::rl_control_module::party_mimic {

using Vec3d = std::array<double, 3>;
using Vec4d = std::array<double, 4>;  // Quaternion stored as [w, x, y, z]
using Mat3d = std::array<double, 9>;  // Row-major 3x3 rotation matrix
using VecXd = std::vector<double>;

// ---- Rotation utilities (matching partymimic/rotations.py & f1_deploy_inputs.py) ----
Vec4d QuatNormalize(const Vec4d& q_wxyz);
Vec4d QuatMul(const Vec4d& a_wxyz, const Vec4d& b_wxyz);
Vec4d QuatExp(const Vec3d& rot_vec_rad);
Mat3d QuatToMat(const Vec4d& q_wxyz);
Vec4d MatToQuat(const Mat3d& R);
double YawFromQuat(const Vec4d& q_wxyz);
Vec4d YawQuat(double yaw_rad);
Vec4d QuatSlerp(const Vec4d& q0_wxyz, const Vec4d& q1_wxyz, double t);
double TiltAngleFromQuat(const Vec4d& q_wxyz);
Vec3d QuatToRpyDeg(const Vec4d& q_wxyz);
Vec4d RpyDegToQuat(const Vec3d& rpy_deg);
Vec3d RelativeQuatRpyDeg(const Vec4d& q_robot_wxyz, const Vec4d& q_ref_wxyz);
Vec3d ProjectedGravityFromQuat(const Vec4d& q_wxyz);
Vec3d RotateVecByQuat(const Vec4d& q_wxyz, const Vec3d& v);
// Minimal world-frame rotation aligning measured upward gravity vector in IMU world frame to +Z.
Vec4d ComputeWorldLevelQuat(const Vec3d& gravity_up_world, double* tilt_rad_out = nullptr);

// Convert an IMU mounted on the upper torso (body DCU / lumbar_pitch_link, aligned with base_link
// at zero lumbar angles) into the pelvis (base_link) frame expected by PartyMimic:
//   R_base_to_torso = R_z(q_yaw) * R_x(-q_roll) * R_y(+q_pitch)
//   R_w_base        = R_w_torso * R_base_to_torso^T
//   w_base_in_base  = R_base_to_torso * w_torso_in_torso - w_rel_in_base (when compensate_gyro=true)
void CompensateTorsoImuToPelvis(const Vec4d& q_w_torso_wxyz, const Vec3d& w_torso_in_torso,
                                double q_lumbar_yaw, double q_lumbar_roll, double q_lumbar_pitch,
                                double dq_lumbar_yaw, double dq_lumbar_roll, double dq_lumbar_pitch,
                                Vec4d& q_w_pelvis_wxyz, Vec3d& w_pelvis_in_pelvis,
                                bool compensate_gyro = true);

// One-sided soft barrier protecting the F1 parallel-ankle FK diamond boundary:
//   c1 = q_pitch + roll_coef * q_roll in [lo_soft, hi_soft] (100% passthrough inside)
//   c2 = q_pitch - roll_coef * q_roll in [lo_soft, hi_soft]
// Outside [lo_soft, hi_soft], smoothly attenuates ONLY the outward-pushing torque component along
// each violated half-plane normal and adds restorative spring + outward-velocity damping.
// Returns true if either half-plane intervened.
bool ApplyAnkleDiamondGuard(double q_pitch, double q_roll, double dq_pitch, double dq_roll,
                            double roll_coef, double lo_soft, double hi_soft, double lo_hard,
                            double hi_hard, double k_wall, double d_wall, double& tau_pitch,
                            double& tau_roll);

// ---- Reference motion clip (50 Hz PartyMimic .npz) ----
struct MotionClip {
  double fps = 50.0;
  int num_joints = 0;
  int num_frames = 0;
  std::vector<std::string> joint_names;  // optional, empty if not present in npz
  std::vector<VecXd> joint_pos;          // [T], each size J
  std::vector<Vec3d> root_pos;           // [T], motion frame xyz
  std::vector<Vec4d> root_quat;          // [T], motion frame unit quat wxyz
};

// Load a 50 Hz PartyMimic motion .npz file (body 0 = pelvis root).
// If expected_joint_names is non-empty and the npz contains joint_names, columns of joint_pos are
// verified and automatically reordered to match expected_joint_names.
// Throws std::runtime_error on I/O, format, fps, shape, or joint-name mismatch errors.
MotionClip LoadMotionNpz(const std::string& npz_path,
                         const std::vector<std::string>& expected_joint_names = {});

// ---- First-frame alignment & playback configuration ----
struct AlignConfig {
  bool align_yaw = true;               // Align IMU yaw to reference frame-0 yaw on reset
  int lead_in_frames = 100;            // Policy-driven cosine ease from current pose to ref[0] (50 Hz)
  int hold_first_frames = 0;           // Optional extra static hold on raw ref[0] before clip starts
  int tail_hold_frames = 12;           // Static padding at tail (>= K+2 avoids last-11-frame artifact)
  int return_to_stand_frames = 100;    // Smooth return from ref[-1] to upright stand pose (0 = disable)
};

// Pure state & input builder for the PartyMimic deploy ONNX graph.
// Exact C++ counterpart of tools/f1_deploy_inputs.py::DeployInputs with first-frame alignment.
class PartyMimicRuntime {
 public:
  struct ResetSummary {
    double delta_yaw_rad = 0.0;
    double max_init_joint_diff_rad = 0.0;
    int lead_in_frames = 0;
    int hold_first_frames = 0;
    int clip_frames = 0;
    int return_frames = 0;
    int total_frames = 0;
  };

  ResetSummary Reset(const MotionClip& raw_clip, const VecXd& default_joint_pos, int history_steps,
                     int goal_frames, const AlignConfig& align_cfg, const VecXd& q_cur,
                     const VecXd& qd_cur, const Vec3d& w_b_cur, const Vec4d& q_imu_pelvis_wxyz,
                     const VecXd& return_stand_pos);

  // Streaming mode (online LocoGen rolling K+2 reference window)
  ResetSummary ResetStreaming(const VecXd& default_joint_pos, int history_steps, int goal_frames,
                              bool align_yaw, const std::vector<VecXd>& window_jq,
                              const std::vector<Vec3d>& window_rp,
                              const std::vector<Vec4d>& window_rq, const VecXd& q_cur,
                              const VecXd& qd_cur, const Vec3d& w_b_cur,
                              const Vec4d& q_imu_pelvis_wxyz);

  // After holding the current action for one 50 Hz period (20 ms):
  // sets a_prev = action and advances reference frame index by 1 (clamped to last frame).
  void ActAndAdvance(const std::vector<float>& action);

  // Streaming mode counterpart: sets a_prev = action and installs the next K+2 reference window.
  void ActAndUpdateWindow(const std::vector<float>& action, const std::vector<VecXd>& window_jq,
                          const std::vector<Vec3d>& window_rp, const std::vector<Vec4d>& window_rq);

  // Append the new sensor observation of the current frame (oldest history step dropped).
  void Observe(const VecXd& q, const VecXd& qd, const Vec3d& w_b, const Vec4d& q_imu_pelvis_wxyz);

  // Populate the four flat float32 input tensors for the deploy ONNX graph:
  //   proprio        [H * (3*J + 6)]
  //   root_quat_hist [H * 8]
  //   ref_joint_pos  [(K + 2) * J]
  //   ref_root       [(K + 2) * 7]
  void FillOnnxInputs(std::vector<float>& proprio, std::vector<float>& root_quat_hist,
                      std::vector<float>& ref_joint_pos, std::vector<float>& ref_root) const;

  int frame_index() const { return streaming_mode_ ? stream_step_count_ : frame_idx_; }
  int clip_start_frame() const { return clip_start_frame_; }
  int clip_end_frame() const { return clip_end_frame_; }
  int total_frames() const { return total_frames_; }
  int history_steps() const { return H_; }
  int goal_frames() const { return K_; }
  int num_joints() const { return J_; }
  int proprio_dim_per_step() const { return P_; }
  bool in_lead_in() const { return !streaming_mode_ && (frame_idx_ < clip_start_frame_); }
  bool clip_finished() const { return !streaming_mode_ && (frame_idx_ >= clip_end_frame_); }
  bool is_streaming() const { return streaming_mode_; }
  const Vec4d& yaw_align_quat() const { return q_yaw_align_; }
  double delta_yaw_rad() const { return delta_yaw_rad_; }
  const VecXd& current_ref_joint_pos() const {
    return eff_jq_[static_cast<size_t>(streaming_mode_ ? 0 : frame_idx_)];
  }
  const Vec4d& current_ref_root_quat() const {
    return eff_rq_[static_cast<size_t>(streaming_mode_ ? 0 : frame_idx_)];
  }
  Vec4d AlignQuatToMotionFrame(const Vec4d& q_imu_pelvis_wxyz) const;

 private:
  void BuildStep(const VecXd& q, const VecXd& qd, const Vec3d& w_b, const Vec4d& q_imu_pelvis_wxyz,
                 float* proprio_dst, float* quat_dst) const;

  int J_ = 0;
  int H_ = 0;
  int K_ = 0;
  int P_ = 0;
  VecXd q0_;

  bool streaming_mode_ = false;
  int stream_step_count_ = 0;
  std::vector<VecXd> eff_jq_;
  std::vector<Vec3d> eff_rp_;
  std::vector<Vec4d> eff_rq_;
  int clip_start_frame_ = 0;
  int clip_end_frame_ = 0;
  int total_frames_ = 0;

  Vec4d q_yaw_align_{1.0, 0.0, 0.0, 0.0};
  double delta_yaw_rad_ = 0.0;
  VecXd a_prev_;
  int frame_idx_ = 0;

  std::vector<float> obs_hist_;   // [H * P]
  std::vector<float> quat_hist_;  // [H * 8]
};

}  // namespace xyber_x1_infer::rl_control_module::party_mimic
