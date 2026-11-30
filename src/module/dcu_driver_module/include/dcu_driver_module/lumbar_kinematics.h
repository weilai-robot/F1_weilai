// 2-DOF parallel lumbar kinematics kernel (URDF-aligned F1/X1 waist linkage).
#pragma once

#include <array>

namespace xyber_x1_infer::dcu_driver_module::lumbar {

using Vec2 = std::array<double, 2>;
using Vec3 = std::array<double, 3>;
using Mat2 = std::array<double, 4>;  // Row-major 2x2: dm / dq, m=[left, right], q=[pitch, roll].

// Each branch represents one crank-rod linkage mounted symmetrically on the upper torso
// (lumbar_pitch_link) and anchored to the lower waist (lumbar_yaw_link), expressed in the
// lumbar universal-joint frame (+X forward, +Y left, +Z up) at zero pose.
//
// Joint convention (matching URDF):
//   q[0] = lumbar_pitch_joint: rotation about +Y (positive = torso bends forward).
//   q[1] = lumbar_roll_joint : rotation about -X (positive = torso tilts left).
//   R_torso(q) = R_x(-q[1]) * R_y(q[0]).
//
// Generalized crank convention:
//   m[k] = 0: crank points along -X in torso frame: B_k(0) = pivot + [-radius, 0, 0].
//   m[k] > 0: crank tip swings downward in torso frame (pushing rod down -> +pitch):
//             B_k(m_k) = pivot + [-radius * cos(m_k), 0, -radius * sin(m_k)].
struct Branch {
  Vec3 pivot;         // Crank pivot center in torso frame (projected to anchor y-plane).
  Vec3 lower_anchor;  // Rod lower attachment point in lumbar_yaw_link frame.
  double radius;      // Crank length [m].
  double length;      // Connecting rod length [m].
};

using Geometry = std::array<Branch, 2>;  // Index 0: left branch, Index 1: right branch.

Geometry default_f1_geometry();

Vec2 constraint_residual(const Geometry& g, const Vec2& pitch_roll, const Vec2& motor);
Vec2 inverse_position(const Geometry& g, const Vec2& pitch_roll);
Vec2 forward_position(const Geometry& g, const Vec2& motor, const Vec2* initial_guess = nullptr);
Mat2 jacobian(const Geometry& g, const Vec2& pitch_roll, const Vec2& motor);

Vec2 joint_to_motor_velocity(const Mat2& j, const Vec2& joint_vel);
Vec2 motor_to_joint_velocity(const Mat2& j, const Vec2& motor_vel);
Vec2 joint_to_motor_torque(const Mat2& j, const Vec2& joint_torque);
Vec2 motor_to_joint_torque(const Mat2& j, const Vec2& motor_torque);
Vec2 joint_to_motor_diagonal_gain(const Mat2& j, const Vec2& joint_gain);

}  // namespace xyber_x1_infer::dcu_driver_module::lumbar
