#pragma once

#include <array>
#include <cstdint>
#include <string>
#include <vector>

#include "control_module/party_mimic_motion.h"

namespace xyber_x1_infer::rl_control_module::party_mimic {

static constexpr int kUnifiedJoints = 29;
static constexpr int kUnifiedHarmonics = 9;
static constexpr int kUnifiedWindowFrames = 12;  // K + 2 with K = 10

struct UnifiedRefFrame {
  Vec3d root_pos{0.0, 0.0, 0.563};
  Vec4d root_quat{1.0, 0.0, 0.0, 0.0};
  std::array<double, kUnifiedJoints> joint_pos{};
};

// 9-harmonic walk/run Fourier model + stand pose + Charleston reference clip
struct UnifiedLocoGenModel {
  int walk_cycle_frames = 40;
  int run_cycle_frames = 34;
  double walk_base_speed = 0.78;
  double run_base_speed = 1.58;
  double run_switch_speed = 0.98;
  double stand_root_z = 0.563;
  std::array<double, kUnifiedJoints> stand_joint_pos{};
  std::array<std::array<double, kUnifiedJoints>, kUnifiedHarmonics> walk_re{};
  std::array<std::array<double, kUnifiedJoints>, kUnifiedHarmonics> walk_im{};
  std::array<std::array<double, kUnifiedJoints>, kUnifiedHarmonics> run_re{};
  std::array<std::array<double, kUnifiedJoints>, kUnifiedHarmonics> run_im{};

  // Yaw-aligned (frame 0 yaw=0, xy=0) Charleston clip
  std::vector<UnifiedRefFrame> dance_frames;
};

struct UnifiedLocoGenConfig {
  double run_switch_up = 0.98;    // walk -> run threshold (m/s); 0.98 matches forward4 exactly
  double run_switch_down = 0.98;  // run -> walk threshold (m/s); set e.g. 0.95 for joystick hysteresis
  double min_cmd_speed = 0.0;     // optional lower clamp for nonzero joystick commands
  double max_cmd_speed = 1.5;     // forward4 validated upper speed bound (m/s)
  double cmd_deadband = 0.0;      // commands < deadband snap to 0
  int bridge_frames = 30;         // walk/run <-> dance bridge duration (50 Hz)
};

enum class UnifiedMode : int32_t {
  kLocomotion = 0,      // stand (cmd=0), walk, or grounded run
  kBridgeToDance = 1,   // 30-frame bridge into Charleston
  kDance = 2,           // 1016-frame Charleston playback
  kDanceHold = 3,       // holding final Charleston pose until cmd > 0 or next dance trigger
  kBridgeFromDance = 4  // 30-frame bridge exiting Charleston into walk/run
};

// Analytic online LocoGen + RefStream window generator.
// Exact C++ counterpart of party_mimic_F/forward4/main.py + check.py/extra.py bridges.
class UnifiedLocoGen {
 public:
  void Init(const UnifiedLocoGenModel& model, const UnifiedLocoGenConfig& cfg);
  void Reset(double init_cmd_v = 0.0, double init_phase = 0.0);

  // Request Charleston dance playback (ignored if already bridging into or playing dance).
  bool TriggerDance();

  // Advance generator by one 50 Hz step with raw forward speed command v in [0, max_cmd_speed].
  // Returns the newly produced current frame (frame 0 of the rolling window).
  UnifiedRefFrame Step(double raw_cmd_v);

  // Build causal 12-frame lookahead window [f, f+1, ..., f+11] by counterfactual continuation
  // of the current command (zero heap allocation in locomotion; exact match to forward4 preview).
  std::array<UnifiedRefFrame, kUnifiedWindowFrames> BuildWindow12() const;

  // Map raw joystick/topic forward velocity using deadband & [min, max] clamping.
  double SanitizeCommand(double raw_cmd_v) const;

  UnifiedMode mode() const { return mode_; }
  double current_cmd() const { return last_cmd_v_; }
  double current_amp() const { return state_[4]; }
  double current_run_blend() const { return state_[1]; }
  double current_phase() const { return phase_; }
  double current_gen_speed() const { return state_[0]; }
  int dance_frame_index() const { return dance_idx_; }
  const UnifiedRefFrame& current_frame() const { return cur_frame_; }

 private:
  struct CoreState {
    double phase = 0.0;
    std::array<double, 2> xy{0.0, 0.0};
    bool has_old = false;
    bool has_frame = false;
    bool ramp = false;
    bool is_running = false;
    double old_v = 0.0;
    int trans_i = 0;
    std::array<double, 5> start{0.0, 0.0, 0.0, 1.0, 0.0};
    std::array<double, 5> end{0.0, 0.0, 0.0, 1.0, 0.0};
    std::array<double, 5> state{0.0, 0.0, 0.0, 1.0, 0.0};
    UnifiedRefFrame cur_frame{};

    UnifiedMode mode = UnifiedMode::kLocomotion;
    int bridge_step = 0;
    int dance_idx = 0;
    double bridge_hold_v = 0.0;
    double bridge_exit_v = 0.0;
    std::array<double, 2> dance_anchor_xy{0.0, 0.0};
    UnifiedRefFrame bridge_base_frame{};
  };

  std::array<double, 5> ComputeStyle(double v, bool running_flag) const;
  UnifiedRefFrame StepCore(CoreState& st, double cmd_v) const;
  UnifiedRefFrame StepLocomotionCore(CoreState& st, double v) const;

  const UnifiedLocoGenModel* model_ = nullptr;
  UnifiedLocoGenConfig cfg_{};
  CoreState st_{};

  // Cached mirrors for fast getters
  UnifiedMode mode_ = UnifiedMode::kLocomotion;
  double last_cmd_v_ = 0.0;
  double phase_ = 0.0;
  int dance_idx_ = 0;
  std::array<double, 5> state_{0.0, 0.0, 0.0, 1.0, 0.0};
  UnifiedRefFrame cur_frame_{};
};

// ---- Analytic 6-DOF F1 Leg Kinematics (matching assets/f1/f1_party.xml) ----

struct F1FootKinematics {
  // World-frame ankle_roll body z height above estimated floor (lowest sole sphere = 0)
  std::array<double, 2> foot_z{0.0357, 0.0357};
  // World-frame ankle_roll rotation matrix row 2 (x, y) = foot_R[i, 2, :2]
  std::array<std::array<double, 2>, 2> foot_R_row2_xy{{{0.0, 0.0}, {0.0, 0.0}}};
  // Relative height of each foot's lowest sole sphere above the lowest sole of either foot (>= 0)
  std::array<double, 2> sole_clearance{0.0, 0.0};
  // World-frame pelvis linear velocity implied by each foot assuming stationary stance contact
  std::array<Vec3d, 2> v_base_from_foot{{{0.0, 0.0, 0.0}, {0.0, 0.0, 0.0}}};
};

F1FootKinematics ComputeF1LegFootKinematics(const Vec4d& q_pelvis_motion_wxyz,
                                            const Vec3d& w_pelvis_in_pelvis,
                                            const std::array<double, kUnifiedJoints>& q,
                                            const std::array<double, kUnifiedJoints>& qd);

// Lightweight stance-weighted kinematic base horizontal velocity estimator (motion world frame)
class KinematicBaseVelEstimator {
 public:
  void Reset();
  Vec3d Update(const F1FootKinematics& fk, double dt_s, double tau_s = 0.06,
               double contact_height_scale = 0.015);
  const Vec3d& vel_world() const { return vel_w_; }

 private:
  bool initialized_ = false;
  Vec3d vel_w_{0.0, 0.0, 0.0};
};

// ---- C7 Residual Control Layer + forward4 Zero-Command Hip Brake ----

struct C7ControlConfig {
  bool enabled = true;
  // Verified C7 parameters from v3b/eval/c7/control.json
  double hip = 0.2;
  double excursion = -0.1;
  double track = 1.5;
  double lead = 0.8;
  double slow = 1.5;
  double bias = 0.018;
  double feedback = 0.1;

  // Internal C7 constants (v3b/control3/run.py)
  double level = 1.4;
  double brake = 5.0;
  double width = 0.015;
  double extra = 0.75;

  // forward4 zero-command hip brake (forward4/main.py)
  double zero_brake_gain = 0.32;

  // Safety toggles for real-robot staged testing
  bool use_vel_feedback = true;
};

// Exact MJCF joint limits from assets/f1/f1_party.xml in F1_JOINT_NAMES order
std::array<double, kUnifiedJoints> F1MjcfJointLowerLimits();
std::array<double, kUnifiedJoints> F1MjcfJointUpperLimits();

// Apply C7 residual control + optional zero-command hip brake at the PD target boundary.
// IMPORTANT: Never write the returned applied_target_q back into the ONNX action history!
std::array<double, kUnifiedJoints> ApplyC7ResidualControl(
    const std::array<double, kUnifiedJoints>& raw_target_q,
    const std::array<double, kUnifiedJoints>& q, const std::array<double, kUnifiedJoints>& qd,
    const F1FootKinematics& fk, const Vec3d& base_vel_xy_w,
    const std::array<UnifiedRefFrame, kUnifiedWindowFrames>& ref_window, double cmd_v,
    double locogen_amp, UnifiedMode mode, const C7ControlConfig& cfg);

// Helper: align a loaded MotionClip (Charleston) so frame 0 has xy=0 and yaw=0,
// matching forward4/main.py lines 15-16.
std::vector<UnifiedRefFrame> PrepareAlignedDanceFrames(const MotionClip& clip);

}  // namespace xyber_x1_infer::rl_control_module::party_mimic
