// 2-DOF parallel lumbar kinematics kernel (URDF-aligned F1/X1 waist linkage).
#include "dcu_driver_module/lumbar_kinematics.h"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace lumbar = xyber_x1_infer::dcu_driver_module::lumbar;

namespace {

constexpr double kPi = 3.141592653589793238462643383279502884;
constexpr double kLengthTolerance = 1.0e-13;
constexpr double kNewtonStepClamp = 0.25;
constexpr int kMaxNewtonIterations = 30;

void require(bool condition, const char* message) {
  if (!condition) throw std::runtime_error(message);
}

bool finite(const lumbar::Vec2& v) { return std::isfinite(v[0]) && std::isfinite(v[1]); }

double dot(const lumbar::Vec3& a, const lumbar::Vec3& b) {
  return a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
}

struct LowerAnchorInTorso {
  lumbar::Vec3 p;
  lumbar::Vec3 dp_dpitch;
  lumbar::Vec3 dp_droll;
};

// Transforms a lower-waist anchor A into the upper-torso frame:
//   p = R_torso(q)^T * A = R_y(-q_pitch) * R_x(+q_roll) * A.
LowerAnchorInTorso lower_in_torso(const lumbar::Vec3& a, const lumbar::Vec2& q) {
  const double cp = std::cos(q[0]), sp = std::sin(q[0]);
  const double cr = std::cos(q[1]), sr = std::sin(q[1]);
  // w = R_x(+q_roll) * a
  const double wx = a[0];
  const double wy = cr * a[1] - sr * a[2];
  const double wz = sr * a[1] + cr * a[2];
  // p = R_y(-q_pitch) * w
  const lumbar::Vec3 p{cp * wx - sp * wz, wy, sp * wx + cp * wz};
  // dp / dq_pitch = d(R_y(-q_pitch))/dq_pitch * w = [-p_z, 0, p_x]
  const lumbar::Vec3 dp_dpitch{-p[2], 0.0, p[0]};
  // dw / dq_roll = [0, -w_z, w_y], so dp / dq_roll = R_y(-q_pitch) * [0, -w_z, w_y]
  const lumbar::Vec3 dp_droll{-sp * wy, -wz, cp * wy};
  return {p, dp_dpitch, dp_droll};
}

struct CrankTipInTorso {
  lumbar::Vec3 b;
  lumbar::Vec3 db_dm;
};

CrankTipInTorso crank_in_torso(const lumbar::Branch& br, double m) {
  const double cm = std::cos(m), sm = std::sin(m);
  const lumbar::Vec3 b{br.pivot[0] - br.radius * cm, br.pivot[1], br.pivot[2] - br.radius * sm};
  const lumbar::Vec3 db_dm{br.radius * sm, 0.0, -br.radius * cm};
  return {b, db_dm};
}

lumbar::Vec2 multiply(const lumbar::Mat2& a, const lumbar::Vec2& x) {
  return {a[0] * x[0] + a[1] * x[1], a[2] * x[0] + a[3] * x[1]};
}

lumbar::Mat2 transpose(const lumbar::Mat2& a) { return {a[0], a[2], a[1], a[3]}; }

lumbar::Mat2 inverse(const lumbar::Mat2& a) {
  const double det = a[0] * a[3] - a[1] * a[2];
  const double scale =
      std::max({std::abs(a[0]), std::abs(a[1]), std::abs(a[2]), std::abs(a[3])});
  require(std::isfinite(det) && scale > 0.0 && std::abs(det) > 1.0e-12 * scale * scale,
          "Singular lumbar motor/joint Jacobian");
  return {a[3] / det, -a[1] / det, -a[2] / det, a[0] / det};
}

void validate_geometry(const lumbar::Geometry& g) {
  for (const auto& br : g) {
    require(std::isfinite(br.radius) && std::isfinite(br.length) && br.radius > 0.0 &&
                br.length > 0.0,
            "Invalid lumbar branch radius/length");
    for (int i = 0; i < 3; ++i) {
      require(std::isfinite(br.pivot[i]) && std::isfinite(br.lower_anchor[i]),
              "Non-finite lumbar branch coordinate");
    }
  }
}

lumbar::Vec2 linear_warm_start(const lumbar::Geometry& g, const lumbar::Vec2& motor) {
  // Near zero: m_L ≈ q_pitch - (y_a / r) * q_roll, m_R ≈ q_pitch + (y_a / r) * q_roll.
  const double half_span = 0.5 * (g[0].lower_anchor[1] - g[1].lower_anchor[1]);
  const double avg_radius = 0.5 * (g[0].radius + g[1].radius);
  const double roll_scale = (std::abs(half_span) > 1.0e-9) ? (avg_radius / (2.0 * half_span)) : 0.0;
  return {0.5 * (motor[0] + motor[1]), roll_scale * (motor[1] - motor[0])};
}

bool solve_newton_fk(const lumbar::Geometry& g, const lumbar::Vec2& motor, lumbar::Vec2 q,
                     lumbar::Vec2& out) {
  for (int iter = 0; iter < kMaxNewtonIterations; ++iter) {
    lumbar::Vec2 res{};
    lumbar::Mat2 g_mat{};
    double max_len_err = 0.0;
    for (int k = 0; k < 2; ++k) {
      const auto lower = lower_in_torso(g[k].lower_anchor, q);
      const auto crank = crank_in_torso(g[k], motor[k]);
      const lumbar::Vec3 d{crank.b[0] - lower.p[0], crank.b[1] - lower.p[1],
                           crank.b[2] - lower.p[2]};
      const double dist_sq = dot(d, d);
      const double dist = std::sqrt(dist_sq);
      max_len_err = std::max(max_len_err, std::abs(dist - g[k].length));
      // g_k(q) = 0.5 * (|B_k - p_k(q)|^2 - L^2) = 0
      res[k] = 0.5 * (dist_sq - g[k].length * g[k].length);
      g_mat[2 * k] = -dot(d, lower.dp_dpitch);
      g_mat[2 * k + 1] = -dot(d, lower.dp_droll);
    }
    if (max_len_err <= kLengthTolerance) {
      out = q;
      return true;
    }
    const double det = g_mat[0] * g_mat[3] - g_mat[1] * g_mat[2];
    const double scale =
        std::max({std::abs(g_mat[0]), std::abs(g_mat[1]), std::abs(g_mat[2]), std::abs(g_mat[3])});
    if (!std::isfinite(det) || scale <= 0.0 || std::abs(det) <= 1.0e-12 * scale * scale) {
      return false;
    }
    double dq0 = -(g_mat[3] * res[0] - g_mat[1] * res[1]) / det;
    double dq1 = -(-g_mat[2] * res[0] + g_mat[0] * res[1]) / det;
    const double step = std::hypot(dq0, dq1);
    if (!std::isfinite(step)) return false;
    if (step > kNewtonStepClamp) {
      const double s = kNewtonStepClamp / step;
      dq0 *= s;
      dq1 *= s;
    }
    q[0] += dq0;
    q[1] += dq1;
  }
  const auto final_err = lumbar::constraint_residual(g, q, motor);
  if (std::max(std::abs(final_err[0]), std::abs(final_err[1])) <= kLengthTolerance) {
    out = q;
    return true;
  }
  return false;
}

}  // namespace

namespace xyber_x1_infer::dcu_driver_module::lumbar {

Geometry default_f1_geometry() {
  // Exact dimensions from F1_29DOF / X1 URDF (waist_motor_b = left, waist_motor_a = right):
  //   lumbar center in base_link: [0.00245, 0, 0.2420]
  //   motor_b (left)  pivot at y=+0.060 (ball plane), z=+0.075; crank r=0.065 along -X; rod L=0.075
  //   motor_a (right) pivot at y=-0.060 (ball plane), z=+0.075; crank r=0.065 along -X; rod L=0.075
  return {
      Branch{{0.0, 0.060, 0.075}, {-0.065, 0.060, 0.0}, 0.065, 0.075},
      Branch{{0.0, -0.060, 0.075}, {-0.065, -0.060, 0.0}, 0.065, 0.075},
  };
}

Vec2 constraint_residual(const Geometry& g, const Vec2& pitch_roll, const Vec2& motor) {
  validate_geometry(g);
  require(finite(pitch_roll) && finite(motor), "Non-finite lumbar state");
  Vec2 result{};
  for (int k = 0; k < 2; ++k) {
    const auto lower = lower_in_torso(g[k].lower_anchor, pitch_roll);
    const auto crank = crank_in_torso(g[k], motor[k]);
    const Vec3 d{crank.b[0] - lower.p[0], crank.b[1] - lower.p[1], crank.b[2] - lower.p[2]};
    result[k] = std::sqrt(dot(d, d)) - g[k].length;
  }
  return result;
}

Vec2 inverse_position(const Geometry& g, const Vec2& pitch_roll) {
  validate_geometry(g);
  require(finite(pitch_roll), "Non-finite lumbar joint position");
  Vec2 result{};
  for (int k = 0; k < 2; ++k) {
    const auto lower = lower_in_torso(g[k].lower_anchor, pitch_roll);
    const Vec3 u{g[k].pivot[0] - lower.p[0], g[k].pivot[1] - lower.p[1],
                 g[k].pivot[2] - lower.p[2]};
    const double rhs =
        (dot(u, u) + g[k].radius * g[k].radius - g[k].length * g[k].length) / (2.0 * g[k].radius);
    const double rho = std::hypot(u[0], u[2]);
    require(rho > 1.0e-12, "Degenerate lumbar crank constraint");
    const double arg = rhs / rho;
    require(arg >= -1.0 - 1.0e-12 && arg <= 1.0 + 1.0e-12, "Unreachable lumbar joint position");
    const double phi = std::atan2(u[2], u[0]);
    // Branch continuous through (pitch=0, roll=0) -> (m_L=0, m_R=0).
    result[k] = std::remainder(phi - std::acos(std::clamp(arg, -1.0, 1.0)), 2.0 * kPi);
  }
  return result;
}

Vec2 forward_position(const Geometry& g, const Vec2& motor, const Vec2* initial_guess) {
  validate_geometry(g);
  require(finite(motor), "Non-finite lumbar motor position");
  Vec2 sol{};
  if (initial_guess && finite(*initial_guess) && solve_newton_fk(g, motor, *initial_guess, sol)) {
    return sol;
  }
  const Vec2 warm = linear_warm_start(g, motor);
  if (solve_newton_fk(g, motor, warm, sol)) {
    return sol;
  }
  if (solve_newton_fk(g, motor, Vec2{0.0, 0.0}, sol)) {
    return sol;
  }
  throw std::runtime_error("Lumbar forward kinematics failed to converge");
}

Mat2 jacobian(const Geometry& g, const Vec2& pitch_roll, const Vec2& motor) {
  validate_geometry(g);
  require(finite(pitch_roll) && finite(motor), "Non-finite lumbar state");
  Mat2 j{};
  for (int k = 0; k < 2; ++k) {
    const auto lower = lower_in_torso(g[k].lower_anchor, pitch_roll);
    const auto crank = crank_in_torso(g[k], motor[k]);
    const Vec3 d{crank.b[0] - lower.p[0], crank.b[1] - lower.p[1], crank.b[2] - lower.p[2]};
    const double denom = dot(d, crank.db_dm);
    require(std::abs(denom) > 1.0e-12 * g[k].length * g[k].radius,
            "Singular lumbar crank Jacobian");
    // d.(db/dm) * dm - d.(dp/dq) * dq = 0  =>  dm/dq = (d . dp/dq) / (d . db/dm)
    j[2 * k] = dot(d, lower.dp_dpitch) / denom;
    j[2 * k + 1] = dot(d, lower.dp_droll) / denom;
  }
  return j;
}

Vec2 joint_to_motor_velocity(const Mat2& j, const Vec2& joint_vel) { return multiply(j, joint_vel); }

Vec2 motor_to_joint_velocity(const Mat2& j, const Vec2& motor_vel) {
  return multiply(inverse(j), motor_vel);
}

Vec2 joint_to_motor_torque(const Mat2& j, const Vec2& joint_torque) {
  return multiply(inverse(transpose(j)), joint_torque);
}

Vec2 motor_to_joint_torque(const Mat2& j, const Vec2& motor_torque) {
  return multiply(transpose(j), motor_torque);
}

Vec2 joint_to_motor_diagonal_gain(const Mat2& j, const Vec2& joint_gain) {
  require(finite(joint_gain) && joint_gain[0] >= 0.0 && joint_gain[1] >= 0.0,
          "Invalid lumbar joint gain");
  // K_q = J^T * K_m * J  =>  K_m = J^{-T} * diag(k_pitch, k_roll) * J^{-1}.
  // Take diagonal entries so motor MIT gains stay non-negative and decoupled at neutral pose.
  const Mat2 j_inv = inverse(j);
  const double km0 = j_inv[0] * j_inv[0] * joint_gain[0] + j_inv[2] * j_inv[2] * joint_gain[1];
  const double km1 = j_inv[1] * j_inv[1] * joint_gain[0] + j_inv[3] * j_inv[3] * joint_gain[1];
  return {km0, km1};
}

}  // namespace xyber_x1_infer::dcu_driver_module::lumbar
