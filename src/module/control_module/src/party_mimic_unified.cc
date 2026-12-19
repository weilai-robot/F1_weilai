#include "control_module/party_mimic_unified.h"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace xyber_x1_infer::rl_control_module::party_mimic {

namespace {

constexpr double kTwoPi = 6.283185307179586476925286766559;

inline double SmoothStep(double t) {
  const double u = std::clamp(t, 0.0, 1.0);
  return u * u * (3.0 - 2.0 * u);
}

inline Vec3d Cross3(const Vec3d& a, const Vec3d& b) {
  return {a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]};
}

inline Mat3d MatMul3(const Mat3d& a, const Mat3d& b) {
  Mat3d c{};
  for (int i = 0; i < 3; ++i) {
    for (int j = 0; j < 3; ++j) {
      c[3 * i + j] = a[3 * i + 0] * b[0 * 3 + j] + a[3 * i + 1] * b[1 * 3 + j] +
                     a[3 * i + 2] * b[2 * 3 + j];
    }
  }
  return c;
}

inline Vec3d MatVec3(const Mat3d& m, const Vec3d& v) {
  return {m[0] * v[0] + m[1] * v[1] + m[2] * v[2], m[3] * v[0] + m[4] * v[1] + m[5] * v[2],
          m[6] * v[0] + m[7] * v[1] + m[8] * v[2]};
}

inline Mat3d RotAxis(int axis, double angle) {
  const double c = std::cos(angle);
  const double s = std::sin(angle);
  if (axis == 0) {
    return {1.0, 0.0, 0.0, 0.0, c, -s, 0.0, s, c};
  }
  if (axis == 1) {
    return {c, 0.0, s, 0.0, 1.0, 0.0, -s, 0.0, c};
  }
  return {c, -s, 0.0, s, c, 0.0, 0.0, 0.0, 1.0};
}

inline UnifiedRefFrame BlendFrameKeepingX(const UnifiedRefFrame& from, const UnifiedRefFrame& to,
                                          double w, double x_override) {
  UnifiedRefFrame out;
  out.root_pos[0] = x_override;
  out.root_pos[1] = (1.0 - w) * from.root_pos[1] + w * to.root_pos[1];
  out.root_pos[2] = (1.0 - w) * from.root_pos[2] + w * to.root_pos[2];
  Vec4d q;
  for (int i = 0; i < 4; ++i) {
    q[static_cast<size_t>(i)] =
        (1.0 - w) * from.root_quat[static_cast<size_t>(i)] + w * to.root_quat[static_cast<size_t>(i)];
  }
  out.root_quat = QuatNormalize(q);
  for (int j = 0; j < kUnifiedJoints; ++j) {
    const size_t uj = static_cast<size_t>(j);
    out.joint_pos[uj] = (1.0 - w) * from.joint_pos[uj] + w * to.joint_pos[uj];
  }
  return out;
}

}  // namespace

std::vector<UnifiedRefFrame> PrepareAlignedDanceFrames(const MotionClip& clip) {
  if (clip.num_frames <= 0 || clip.num_joints != kUnifiedJoints) {
    throw std::runtime_error("PrepareAlignedDanceFrames: invalid Charleston clip dimensions");
  }
  // Exact match to forward4/main.py lines 15-16:
  //   rot = Rotation.from_euler('z', -2 * arctan2(D[0, 6], D[0, 3]))
  //   D[:, :3] = rot.apply(D[:, :3] - [D[0, 0], D[0, 1], 0])
  //   D[:, 3:7] = rot * D[:, 3:7]
  const Vec4d q0 = QuatNormalize(clip.root_quat[0]);
  const double yaw0 = 2.0 * std::atan2(q0[3], q0[0]);
  const Vec4d q_rot = YawQuat(-yaw0);
  const Vec3d p0 = clip.root_pos[0];

  std::vector<UnifiedRefFrame> out;
  out.reserve(static_cast<size_t>(clip.num_frames));
  for (int f = 0; f < clip.num_frames; ++f) {
    UnifiedRefFrame fr;
    const Vec3d dp{clip.root_pos[static_cast<size_t>(f)][0] - p0[0],
                   clip.root_pos[static_cast<size_t>(f)][1] - p0[1],
                   clip.root_pos[static_cast<size_t>(f)][2]};
    fr.root_pos = RotateVecByQuat(q_rot, dp);
    fr.root_quat = QuatNormalize(QuatMul(q_rot, clip.root_quat[static_cast<size_t>(f)]));
    // Keep quaternion hemisphere continuous with previous frame
    if (f > 0) {
      const Vec4d& prev = out.back().root_quat;
      const double dot = prev[0] * fr.root_quat[0] + prev[1] * fr.root_quat[1] +
                         prev[2] * fr.root_quat[2] + prev[3] * fr.root_quat[3];
      if (dot < 0.0) {
        for (double& c : fr.root_quat) c = -c;
      }
    }
    for (int j = 0; j < kUnifiedJoints; ++j) {
      fr.joint_pos[static_cast<size_t>(j)] =
          clip.joint_pos[static_cast<size_t>(f)][static_cast<size_t>(j)];
    }
    out.push_back(fr);
  }
  return out;
}

// ---- UnifiedLocoGen ----

void UnifiedLocoGen::Init(const UnifiedLocoGenModel& model, const UnifiedLocoGenConfig& cfg) {
  model_ = &model;
  cfg_ = cfg;
  Reset(0.0, 0.0);
}

void UnifiedLocoGen::Reset(double init_cmd_v, double init_phase) {
  if (!model_) {
    throw std::runtime_error("UnifiedLocoGen::Reset called before Init");
  }
  st_ = CoreState{};
  st_.phase = init_phase;
  st_.mode = UnifiedMode::kLocomotion;
  st_.cur_frame.root_pos = {0.0, 0.0, model_->stand_root_z};
  st_.cur_frame.root_quat = {1.0, 0.0, 0.0, 0.0};
  st_.cur_frame.joint_pos = model_->stand_joint_pos;

  // Emit initial frame (matches forward4 first step at frame 0)
  (void)Step(init_cmd_v);
}

double UnifiedLocoGen::SanitizeCommand(double raw_cmd_v) const {
  if (!std::isfinite(raw_cmd_v) || raw_cmd_v <= cfg_.cmd_deadband) {
    return 0.0;
  }
  double v = std::clamp(raw_cmd_v, 0.0, cfg_.max_cmd_speed);
  if (v > 0.0 && cfg_.min_cmd_speed > 0.0 && v < cfg_.min_cmd_speed) {
    v = cfg_.min_cmd_speed;
  }
  return v;
}

bool UnifiedLocoGen::TriggerDance() {
  if (!model_ || model_->dance_frames.empty()) return false;
  if (st_.mode == UnifiedMode::kBridgeToDance || st_.mode == UnifiedMode::kDance) {
    return false;
  }
  st_.mode = UnifiedMode::kBridgeToDance;
  st_.bridge_step = 0;
  st_.dance_idx = 0;
  st_.bridge_hold_v = st_.has_old ? st_.old_v : 0.0;
  st_.bridge_base_frame = st_.cur_frame;
  mode_ = st_.mode;
  return true;
}

std::array<double, 5> UnifiedLocoGen::ComputeStyle(double v, bool running_flag) const {
  const double r = running_flag ? 1.0 : 0.0;
  const double b = running_flag ? model_->run_base_speed : model_->walk_base_speed;
  const double L = static_cast<double>(running_flag ? model_->run_cycle_frames
                                                    : model_->walk_cycle_frames);
  const double scale = (v > 0.0) ? std::pow(v / b, 0.22) : 1.0;
  double h = (v > 0.0) ? (v / (b * L * scale)) : 0.0;
  if (running_flag && v > 0.0) {
    h = std::max(0.021, h * 1.035);
  } else if (v > 0.0) {
    h *= 1.0 + 0.07 * SmoothStep((v - 0.8) / 0.18);
  }
  return {v, r, h, scale, (v > 0.0) ? 1.0 : 0.0};
}

UnifiedRefFrame UnifiedLocoGen::StepLocomotionCore(CoreState& st, double v) const {
  v = std::clamp(v, 0.0, cfg_.max_cmd_speed);
  if (!st.has_old || st.old_v != v) {
    // Hysteresis gait selection (with run_switch_up == run_switch_down == 0.98, exact match to forward4)
    if (v <= 0.0) {
      // keep running flag when decelerating to 0 (matches forward4 end[1:4] = start[1:4])
    } else if (st.is_running) {
      if (v < cfg_.run_switch_down) st.is_running = false;
    } else {
      if (v >= cfg_.run_switch_up) st.is_running = true;
    }

    st.ramp = st.has_old && (v > 0.0) && (st.old_v > 0.0) && (std::abs(v - st.old_v) < 0.015);
    st.start = st.has_old ? st.state : ComputeStyle(v, st.is_running);
    st.old_v = v;
    st.has_old = true;
    st.trans_i = 0;
    st.end = ComputeStyle(v, st.is_running);
    if (v == 0.0) {
      st.end[1] = st.start[1];
      st.end[2] = st.start[2];
      st.end[3] = st.start[3];
    }
  }

  ++st.trans_i;
  const double denom = (v == 0.0) ? 42.0 : 34.0;
  const double w = SmoothStep(static_cast<double>(st.trans_i) / denom);
  for (int k = 0; k < 5; ++k) {
    st.state[static_cast<size_t>(k)] =
        (1.0 - w) * st.start[static_cast<size_t>(k)] + w * st.end[static_cast<size_t>(k)];
  }
  if (st.ramp && st.trans_i == 1) {
    for (int k = 0; k < 5; ++k) {
      st.state[static_cast<size_t>(k)] =
          0.88 * st.start[static_cast<size_t>(k)] + 0.12 * st.end[static_cast<size_t>(k)];
    }
    st.start = st.state;
  }

  const double u = st.state[0];
  const double r = st.state[1];
  const double h = st.state[2];
  const double scale = st.state[3];
  const double amp = st.state[4];

  if (st.has_frame) {
    if (amp > 0.0) {
      st.phase += h * (0.55 + 0.45 * amp);
    }
    st.xy[0] += u / 50.0;
  }

  const double t = kTwoPi * st.phase;
  std::array<double, kUnifiedHarmonics> cos_kt{};
  std::array<double, kUnifiedHarmonics> sin_kt{};
  cos_kt[0] = 1.0;
  sin_kt[0] = 0.0;
  for (int k = 1; k < kUnifiedHarmonics; ++k) {
    const double ang = static_cast<double>(k) * t;
    cos_kt[static_cast<size_t>(k)] = 2.0 * std::cos(ang);
    sin_kt[static_cast<size_t>(k)] = 2.0 * std::sin(ang);
  }

  std::array<double, kUnifiedJoints> j{};
  for (int d = 0; d < kUnifiedJoints; ++d) {
    const size_t ud = static_cast<size_t>(d);
    double sum = 0.0;
    for (int k = 0; k < kUnifiedHarmonics; ++k) {
      const size_t uk = static_cast<size_t>(k);
      const double c_re = (1.0 - r) * model_->walk_re[uk][ud] + r * model_->run_re[uk][ud];
      const double c_im = (1.0 - r) * model_->walk_im[uk][ud] + r * model_->run_im[uk][ud];
      // Real part of (cos_kt + i * sin_kt) * (c_re + i * c_im)
      sum += cos_kt[uk] * c_re - sin_kt[uk] * c_im;
    }
    j[ud] = sum;
  }

  // Stride length correction about midstance, compensate at ankle (forward4/main.py:57-59)
  for (const int k : {0, 6}) {
    const double delta = (scale - 1.0) * (j[static_cast<size_t>(k)] + 0.58 * j[static_cast<size_t>(k + 3)]);
    j[static_cast<size_t>(k)] += delta;
    j[static_cast<size_t>(k + 4)] -= 0.65 * delta;
  }
  const double arm_mult = 1.0 + 0.35 * (scale - 1.0);
  for (int d = 15; d < kUnifiedJoints; ++d) {
    j[static_cast<size_t>(d)] *= arm_mult;
  }

  UnifiedRefFrame fr;
  const double y_sway = (0.028 - 0.009 * r) * std::cos(t);
  const double z_bob = 0.563 + 0.002 * r + (0.009 - 0.027 * r) * std::cos(2.0 * t);

  fr.root_pos[0] = st.xy[0];
  fr.root_pos[1] = amp * y_sway + st.xy[1];
  fr.root_pos[2] = amp * z_bob + (1.0 - amp) * model_->stand_root_z;
  fr.root_quat = {1.0, 0.0, 0.0, 0.0};
  for (int d = 0; d < kUnifiedJoints; ++d) {
    const size_t ud = static_cast<size_t>(d);
    fr.joint_pos[ud] = amp * j[ud] + (1.0 - amp) * model_->stand_joint_pos[ud];
  }

  st.has_frame = true;
  st.cur_frame = fr;
  return fr;
}

UnifiedRefFrame UnifiedLocoGen::StepCore(CoreState& st, double cmd_v) const {
  if (st.mode == UnifiedMode::kLocomotion) {
    return StepLocomotionCore(st, cmd_v);
  }

  const int n_bridge = std::max(1, cfg_.bridge_frames);
  const double denom = static_cast<double>(n_bridge + 1);

  if (st.mode == UnifiedMode::kBridgeToDance) {
    ++st.bridge_step;
    const double s = SmoothStep(static_cast<double>(st.bridge_step) / denom);
    const double w = 1.0 - (1.0 - s) * (1.0 - s);

    UnifiedRefFrame base = StepLocomotionCore(st, st.bridge_hold_v);
    st.xy[0] -= st.bridge_hold_v * w / 50.0;
    UnifiedRefFrame target = model_->dance_frames[0];
    // Anchor dance_frames[0] y to current xy[1] so lateral offset doesn't jump
    target.root_pos[1] += st.xy[1];
    UnifiedRefFrame blended = BlendFrameKeepingX(base, target, w, st.xy[0]);
    st.cur_frame = blended;

    if (st.bridge_step >= n_bridge) {
      st.mode = UnifiedMode::kDance;
      st.dance_idx = 0;
      st.dance_anchor_xy = st.xy;
    }
    return blended;
  }

  if (st.mode == UnifiedMode::kDance) {
    const int n_dance = static_cast<int>(model_->dance_frames.size());
    const int idx = std::clamp(st.dance_idx, 0, n_dance - 1);
    UnifiedRefFrame fr = model_->dance_frames[static_cast<size_t>(idx)];
    fr.root_pos[0] += st.dance_anchor_xy[0];
    fr.root_pos[1] += st.dance_anchor_xy[1];
    st.cur_frame = fr;
    ++st.dance_idx;
    if (st.dance_idx >= n_dance) {
      st.xy[0] = fr.root_pos[0];
      st.xy[1] = fr.root_pos[1];
      st.mode = UnifiedMode::kDanceHold;
    }
    return fr;
  }

  if (st.mode == UnifiedMode::kDanceHold) {
    if (cmd_v > 0.0) {
      st.mode = UnifiedMode::kBridgeFromDance;
      st.bridge_step = 0;
      st.bridge_exit_v = cmd_v;
      st.bridge_base_frame = st.cur_frame;
      st.has_old = false;
      st.is_running = (cmd_v >= cfg_.run_switch_up);
      // Fall through to execute bridge step 1 immediately
    } else {
      return st.cur_frame;
    }
  }

  // UnifiedMode::kBridgeFromDance (exact match to forward4/extra.py:7-9)
  ++st.bridge_step;
  const double v = st.bridge_exit_v;
  const double s = SmoothStep(static_cast<double>(st.bridge_step) / denom);
  const double w = s * s;
  const bool run_flag = (v >= cfg_.run_switch_up);
  const auto sty = ComputeStyle(v, run_flag);
  st.phase -= (1.0 - w) * sty[2];
  UnifiedRefFrame loco = StepLocomotionCore(st, v);
  st.xy[0] -= (1.0 - w) * v / 50.0;
  UnifiedRefFrame blended = BlendFrameKeepingX(st.bridge_base_frame, loco, w, st.xy[0]);
  st.cur_frame = blended;
  if (st.bridge_step >= n_bridge) {
    st.mode = UnifiedMode::kLocomotion;
  }
  return blended;
}

UnifiedRefFrame UnifiedLocoGen::Step(double raw_cmd_v) {
  const double v = SanitizeCommand(raw_cmd_v);
  last_cmd_v_ = v;
  cur_frame_ = StepCore(st_, v);
  mode_ = st_.mode;
  phase_ = st_.phase;
  dance_idx_ = st_.dance_idx;
  state_ = st_.state;
  return cur_frame_;
}

std::array<UnifiedRefFrame, kUnifiedWindowFrames> UnifiedLocoGen::BuildWindow12() const {
  std::array<UnifiedRefFrame, kUnifiedWindowFrames> win{};
  win[0] = st_.cur_frame;
  CoreState sim = st_;
  const double hold_v = last_cmd_v_;
  for (int k = 1; k < kUnifiedWindowFrames; ++k) {
    win[static_cast<size_t>(k)] = StepCore(sim, hold_v);
  }
  return win;
}

// ---- Analytic 6-DOF F1 Leg Kinematics ----

F1FootKinematics ComputeF1LegFootKinematics(const Vec4d& q_pelvis_motion_wxyz,
                                            const Vec3d& w_pelvis_in_pelvis,
                                            const std::array<double, kUnifiedJoints>& q,
                                            const std::array<double, kUnifiedJoints>& qd) {
  // Exact body offsets and joint axes from assets/f1/f1_party.xml
  static constexpr std::array<std::array<Vec3d, 6>, 2> kOffsets{{
      {{
          {0.0, 0.06945, 0.0},
          {0.02835, 0.08505, 0.0},
          {-0.03835, 0.0, -0.10005},
          {0.01, 0.02845, -0.13595},
          {0.0, -0.02695, -0.33},
          {0.0, 0.0, 0.0},
      }},
      {{
          {0.0, -0.06945, 0.0},
          {0.02835, -0.08505, 0.0},
          {-0.03835, 0.0, -0.10005},
          {0.01, -0.02845, -0.13595},
          {0.0, 0.02695, -0.33},
          {0.0, 0.0, 0.0},
      }},
  }};
  // hip_pitch(Y), hip_roll(X), hip_yaw(Z), knee_pitch(Y), ankle_pitch(Y), ankle_roll(X)
  static constexpr std::array<int, 6> kAxes{1, 0, 2, 1, 1, 0};
  static constexpr std::array<std::array<Vec3d, 4>, 2> kFootCorners{{
      {{
          {-0.0967167, -0.0395003, -0.0336583},
          {0.107069, -0.0395003, -0.0336583},
          {-0.0967167, 0.0365004, -0.0336583},
          {0.107069, 0.0365004, -0.0336583},
      }},
      {{
          {-0.0967156, -0.0365003, -0.0336583},
          {0.10707, -0.0365003, -0.0336583},
          {-0.0967156, 0.0395004, -0.0336583},
          {0.10707, 0.0395004, -0.0336583},
      }},
  }};
  static constexpr double kSphereRadius = 0.002;

  const Mat3d R_wb = QuatToMat(QuatNormalize(q_pelvis_motion_wxyz));
  F1FootKinematics out;
  std::array<double, 2> foot_rel_z{0.0, 0.0};
  std::array<double, 2> sole_min_z{1e9, 1e9};

  for (int leg = 0; leg < 2; ++leg) {
    const int base_idx = (leg == 0) ? 0 : 6;
    Vec3d p{0.0, 0.0, 0.0};
    Mat3d R{1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0};

    std::array<Vec3d, 6> joint_pos_b{};
    std::array<Vec3d, 6> joint_axis_b{};

    for (int k = 0; k < 6; ++k) {
      const Vec3d off = MatVec3(R, kOffsets[static_cast<size_t>(leg)][static_cast<size_t>(k)]);
      p = {p[0] + off[0], p[1] + off[1], p[2] + off[2]};
      joint_pos_b[static_cast<size_t>(k)] = p;
      const int ax = kAxes[static_cast<size_t>(k)];
      // Axis column of current R before rotating around it (invariant to rotation about same axis)
      joint_axis_b[static_cast<size_t>(k)] = {R[ax], R[3 + ax], R[6 + ax]};
      R = MatMul3(R, RotAxis(ax, q[static_cast<size_t>(base_idx + k)]));
    }

    // Foot origin linear velocity in pelvis frame via geometric Jacobian
    Vec3d v_foot_b{0.0, 0.0, 0.0};
    for (int k = 0; k < 6; ++k) {
      const Vec3d r_vec{p[0] - joint_pos_b[static_cast<size_t>(k)][0],
                        p[1] - joint_pos_b[static_cast<size_t>(k)][1],
                        p[2] - joint_pos_b[static_cast<size_t>(k)][2]};
      const Vec3d col = Cross3(joint_axis_b[static_cast<size_t>(k)], r_vec);
      const double dq = qd[static_cast<size_t>(base_idx + k)];
      v_foot_b[0] += col[0] * dq;
      v_foot_b[1] += col[1] * dq;
      v_foot_b[2] += col[2] * dq;
    }

    const Vec3d wxp = Cross3(w_pelvis_in_pelvis, p);
    const Vec3d v_rel_b{-(v_foot_b[0] + wxp[0]), -(v_foot_b[1] + wxp[1]), -(v_foot_b[2] + wxp[2])};
    out.v_base_from_foot[static_cast<size_t>(leg)] = MatVec3(R_wb, v_rel_b);

    const Mat3d R_wf = MatMul3(R_wb, R);
    out.foot_R_row2_xy[static_cast<size_t>(leg)] = {R_wf[6], R_wf[7]};

    const Vec3d p_rel_w = MatVec3(R_wb, p);
    foot_rel_z[static_cast<size_t>(leg)] = p_rel_w[2];

    double min_z = 1e9;
    for (int c = 0; c < 4; ++c) {
      const Vec3d cw = MatVec3(R_wf, kFootCorners[static_cast<size_t>(leg)][static_cast<size_t>(c)]);
      min_z = std::min(min_z, p_rel_w[2] + cw[2] - kSphereRadius);
    }
    sole_min_z[static_cast<size_t>(leg)] = min_z;
  }

  const double z_ground = std::min(sole_min_z[0], sole_min_z[1]);
  for (int leg = 0; leg < 2; ++leg) {
    out.foot_z[static_cast<size_t>(leg)] = foot_rel_z[static_cast<size_t>(leg)] - z_ground;
    out.sole_clearance[static_cast<size_t>(leg)] =
        std::max(0.0, sole_min_z[static_cast<size_t>(leg)] - z_ground);
  }
  return out;
}

// ---- KinematicBaseVelEstimator ----

void KinematicBaseVelEstimator::Reset() {
  initialized_ = false;
  vel_w_ = {0.0, 0.0, 0.0};
}

Vec3d KinematicBaseVelEstimator::Update(const F1FootKinematics& fk, double dt_s, double tau_s,
                                        double contact_height_scale) {
  const double scale = std::max(1e-4, contact_height_scale);
  const double w0 = std::exp(-fk.sole_clearance[0] / scale);
  const double w1 = std::exp(-fk.sole_clearance[1] / scale);
  const double wsum = std::max(1e-9, w0 + w1);

  Vec3d raw{};
  for (int i = 0; i < 3; ++i) {
    raw[static_cast<size_t>(i)] =
        (w0 * fk.v_base_from_foot[0][static_cast<size_t>(i)] +
         w1 * fk.v_base_from_foot[1][static_cast<size_t>(i)]) /
        wsum;
    raw[static_cast<size_t>(i)] = std::clamp(raw[static_cast<size_t>(i)], -2.5, 2.5);
  }

  if (!initialized_ || tau_s <= 1e-6 || dt_s <= 0.0) {
    vel_w_ = raw;
    initialized_ = true;
  } else {
    const double alpha = 1.0 - std::exp(-dt_s / tau_s);
    for (int i = 0; i < 3; ++i) {
      const size_t ui = static_cast<size_t>(i);
      vel_w_[ui] = (1.0 - alpha) * vel_w_[ui] + alpha * raw[ui];
    }
  }
  return vel_w_;
}

// ---- C7 Residual Control Layer ----

std::array<double, kUnifiedJoints> F1MjcfJointLowerLimits() {
  return {
      -1.5708,  -0.349066, -1.5708, 0.0,     -0.523599, -0.523599,  // left leg
      -1.5708,  -1.5708,   -1.5708, 0.0,     -0.523599, -0.523599,  // right leg
      -1.0,     -0.25,     -0.15,                                   // lumbar
      -2.5,     -2.0,      -1.8,    0.0,     -1.8,      -0.4, -0.4, // left arm
      -2.5,     -2.0,      -1.8,    0.0,     -1.8,      -0.4, -0.4  // right arm
  };
}

std::array<double, kUnifiedJoints> F1MjcfJointUpperLimits() {
  return {
      1.5708,   1.5708,   1.5708,   1.5708,  0.523599, 0.523599,    // left leg
      1.5708,   0.349066, 1.5708,   1.5708,  0.523599, 0.523599,    // right leg
      1.0,      0.25,     0.45,                                     // lumbar
      1.5,      0.0,      1.8,      2.0,     1.8,      0.4, 0.4,    // left arm
      1.5,      0.0,      1.8,      2.0,     1.8,      0.4, 0.4     // right arm
  };
}

std::array<double, kUnifiedJoints> ApplyC7ResidualControl(
    const std::array<double, kUnifiedJoints>& raw_target_q,
    const std::array<double, kUnifiedJoints>& q, const std::array<double, kUnifiedJoints>& qd,
    const F1FootKinematics& fk, const Vec3d& base_vel_xy_w,
    const std::array<UnifiedRefFrame, kUnifiedWindowFrames>& ref_window, double cmd_v,
    double locogen_amp, UnifiedMode mode, const C7ControlConfig& cfg) {
  std::array<double, kUnifiedJoints> u = raw_target_q;
  if (!cfg.enabled) {
    return u;
  }

  // Reference velocities matching v3b/control3/run.py:60 and forward4/main.py:88
  const Vec3d velocity{50.0 * (ref_window[1].root_pos[0] - ref_window[0].root_pos[0]),
                       50.0 * (ref_window[1].root_pos[1] - ref_window[0].root_pos[1]),
                       50.0 * (ref_window[1].root_pos[2] - ref_window[0].root_pos[2])};
  const Vec3d next_v{50.0 * (ref_window[5].root_pos[0] - ref_window[4].root_pos[0]),
                     50.0 * (ref_window[5].root_pos[1] - ref_window[4].root_pos[1]),
                     50.0 * (ref_window[5].root_pos[2] - ref_window[4].root_pos[2])};
  const auto& r = ref_window[0].joint_pos;
  const auto& future = ref_window[2].joint_pos;

  const double speed = std::hypot(velocity[0], velocity[1]);
  const double next_speed = std::hypot(next_v[0], next_v[1]);

  // 1. Low/mid translation speed: suppress sole inclination near the floor
  const double mid = std::clamp((1.3 - speed) / 0.4, 0.0, 1.0) *
                     std::clamp((speed - 0.45) / 0.25, 0.0, 1.0);
  const double gain = cfg.level * std::clamp((1.0 - speed) / 0.45, 0.0, 1.0) + cfg.extra * mid;
  for (int i = 0; i < 2; ++i) {
    const int j = (i == 0) ? 4 : 10;
    const double x = fk.foot_R_row2_xy[static_cast<size_t>(i)][0];
    const double y = fk.foot_R_row2_xy[static_cast<size_t>(i)][1];
    const double w = gain * std::clamp((0.16 - fk.foot_z[static_cast<size_t>(i)]) / 0.06, 0.0, 1.0);
    u[static_cast<size_t>(j)] += w * x;
    u[static_cast<size_t>(j + 1)] -= w * y;
  }

  // 2. Fast reference motion: sagittal hip excursion, tracking, lead, deceleration, spread, pitch fb
  const double fast = std::clamp((speed - 1.0) / 0.4, 0.0, 1.0);
  const double amp =
      cfg.hip * fast * (qd[0] - qd[6]) * 0.1 + fast * cfg.excursion * (r[0] - r[6]);
  const double decel = std::clamp((speed - next_speed - 0.02) / 0.08, 0.0, 1.0);
  for (int k = 0; k < kUnifiedJoints; ++k) {
    const size_t uk = static_cast<size_t>(k);
    u[uk] += fast * (cfg.track * (r[uk] - q[uk]) + cfg.lead * (future[uk] - r[uk]));
    u[uk] += cfg.slow * fast * decel * (r[uk] - q[uk] + 0.6 * (future[uk] - r[uk]));
  }

  const double spread = cfg.width * mid + cfg.bias * fast;
  if (cfg.use_vel_feedback) {
    const double proj_v =
        (base_vel_xy_w[0] * velocity[0] + base_vel_xy_w[1] * velocity[1]) / std::max(speed, 0.01);
    const double error = speed - proj_v;
    const double pitch = fast * cfg.feedback * std::clamp(error, -0.35, 0.35);
    u[0] += pitch;
    u[6] += pitch;
  }
  u[1] += spread;
  u[7] -= spread;
  u[0] += amp;
  u[6] -= amp;

  // 3. Predictive ordinary joint limit push + coupled ankle diamond brake (p = q + 0.025*qd)
  const auto lo = F1MjcfJointLowerLimits();
  const auto hi = F1MjcfJointUpperLimits();
  std::array<double, kUnifiedJoints> p{};
  for (int k = 0; k < kUnifiedJoints; ++k) {
    const size_t uk = static_cast<size_t>(k);
    p[uk] = q[uk] + 0.025 * qd[uk];
    const double clamped = std::clamp(p[uk], lo[uk] + 0.045, hi[uk] - 0.045);
    u[uk] += std::clamp(3.0 * (clamped - p[uk]), -0.3, 0.3);
  }
  for (const int j : {4, 10}) {
    const size_t uj = static_cast<size_t>(j);
    for (const double sign : {-0.68, 0.68}) {
      const double z = p[uj] + sign * p[uj + 1];
      const double b = cfg.brake * (std::clamp(z, -0.415, 0.52) - z);
      u[uj] += b * 0.65;
      u[uj + 1] += sign * b;
    }
  }

  // 4. forward4 zero-command hip brake (forward4/main.py:90-93)
  if (cfg.use_vel_feedback && mode == UnifiedMode::kLocomotion && cmd_v == 0.0) {
    const double fb = cfg.zero_brake_gain * (1.0 - locogen_amp) *
                      std::clamp(velocity[0] - base_vel_xy_w[0], -0.8, 0.8);
    u[0] += fb;
    u[6] += fb;
  }

  return u;
}

}  // namespace xyber_x1_infer::rl_control_module::party_mimic
