#pragma once
// Rotation/FK migrated from party_mimic_dance d8153d1.
#include <algorithm>
#include <array>
#include <cmath>
#include <vector>
namespace xyber_x1_infer::rl_control_module::beyond_mimic {
using Vec3d=std::array<double,3>; using Vec4d=std::array<double,4>; using Mat3d=std::array<double,9>; constexpr double kPi=3.14159265358979323846;
inline Mat3d MatMul(const Mat3d& A, const Mat3d& B) {
  Mat3d C{};
  for (int r = 0; r < 3; ++r) {
    for (int c = 0; c < 3; ++c) {
      C[r * 3 + c] = A[r * 3 + 0] * B[0 * 3 + c] + A[r * 3 + 1] * B[1 * 3 + c] +
                     A[r * 3 + 2] * B[2 * 3 + c];
    }
  }
  return C;
}

inline Mat3d MatTranspose(const Mat3d& A) {
  return {A[0], A[3], A[6], A[1], A[4], A[7], A[2], A[5], A[8]};
}

inline Vec3d MatVecMul(const Mat3d& A, const Vec3d& v) {
  return {A[0] * v[0] + A[1] * v[1] + A[2] * v[2], A[3] * v[0] + A[4] * v[1] + A[5] * v[2],
          A[6] * v[0] + A[7] * v[1] + A[8] * v[2]};
}

inline Vec4d QuatNormalize(const Vec4d& q) {
  const double n = std::sqrt(q[0] * q[0] + q[1] * q[1] + q[2] * q[2] + q[3] * q[3]);
  if (!std::isfinite(n) || n < 1e-12) {
    return {1.0, 0.0, 0.0, 0.0};
  }
  return {q[0] / n, q[1] / n, q[2] / n, q[3] / n};
}

inline Vec4d QuatMul(const Vec4d& a, const Vec4d& b) {
  return {a[0] * b[0] - a[1] * b[1] - a[2] * b[2] - a[3] * b[3],
          a[0] * b[1] + a[1] * b[0] + a[2] * b[3] - a[3] * b[2],
          a[0] * b[2] - a[1] * b[3] + a[2] * b[0] + a[3] * b[1],
          a[0] * b[3] + a[1] * b[2] - a[2] * b[1] + a[3] * b[0]};
}

inline Mat3d QuatToMat(const Vec4d& q_in) {
  const Vec4d q = QuatNormalize(q_in);
  const double w = q[0], x = q[1], y = q[2], z = q[3];
  return {1.0 - 2.0 * (y * y + z * z), 2.0 * (x * y - w * z),       2.0 * (x * z + w * y),
          2.0 * (x * y + w * z),       1.0 - 2.0 * (x * x + z * z), 2.0 * (y * z - w * x),
          2.0 * (x * z - w * y),       2.0 * (y * z + w * x),       1.0 - 2.0 * (x * x + y * y)};
}

inline Vec4d MatToQuat(const Mat3d& R) {
  const double tr = R[0] + R[4] + R[8];
  Vec4d q{};
  if (tr > 0.0) {
    const double s = 2.0 * std::sqrt(tr + 1.0);
    q = {0.25 * s, (R[7] - R[5]) / s, (R[2] - R[6]) / s, (R[3] - R[1]) / s};
  } else if (R[0] > R[4] && R[0] > R[8]) {
    const double s = 2.0 * std::sqrt(1.0 + R[0] - R[4] - R[8]);
    q = {(R[7] - R[5]) / s, 0.25 * s, (R[1] + R[3]) / s, (R[2] + R[6]) / s};
  } else if (R[4] > R[8]) {
    const double s = 2.0 * std::sqrt(1.0 + R[4] - R[0] - R[8]);
    q = {(R[2] - R[6]) / s, (R[1] + R[3]) / s, 0.25 * s, (R[5] + R[7]) / s};
  } else {
    const double s = 2.0 * std::sqrt(1.0 + R[8] - R[0] - R[4]);
    q = {(R[3] - R[1]) / s, (R[2] + R[6]) / s, (R[5] + R[7]) / s, 0.25 * s};
  }
  q = QuatNormalize(q);
  if (q[0] < 0.0) {
    q = {-q[0], -q[1], -q[2], -q[3]};
  }
  return q;
}

inline double YawFromQuat(const Vec4d& q_wxyz) {
  const Mat3d R = QuatToMat(q_wxyz);
  return std::atan2(R[3], R[0]);
}

inline Vec4d YawQuat(double yaw_rad) {
  return {std::cos(0.5 * yaw_rad), 0.0, 0.0, std::sin(0.5 * yaw_rad)};
}

inline Vec4d QuatSlerp(const Vec4d& q0_in, const Vec4d& q1_in, double t) {
  Vec4d q0 = QuatNormalize(q0_in);
  Vec4d q1 = QuatNormalize(q1_in);
  double dot = q0[0] * q1[0] + q0[1] * q1[1] + q0[2] * q1[2] + q0[3] * q1[3];
  if (dot < 0.0) {
    q1 = {-q1[0], -q1[1], -q1[2], -q1[3]};
    dot = -dot;
  }
  dot = std::clamp(dot, 0.0, 1.0);
  const double theta = std::acos(dot);
  const double sin_theta = std::sin(theta);
  double w0 = 1.0 - t;
  double w1 = t;
  if (sin_theta > 1e-6) {
    w0 = std::sin((1.0 - t) * theta) / sin_theta;
    w1 = std::sin(t * theta) / sin_theta;
  }
  return QuatNormalize({w0 * q0[0] + w1 * q1[0], w0 * q0[1] + w1 * q1[1],
                        w0 * q0[2] + w1 * q1[2], w0 * q0[3] + w1 * q1[3]});
}

inline double TiltAngleFromQuat(const Vec4d& q_wxyz) {
  const Mat3d R = QuatToMat(q_wxyz);
  return std::acos(std::clamp(R[8], -1.0, 1.0));
}

inline Vec3d QuatToRpyDeg(const Vec4d& q_wxyz) {
  constexpr double kRad2Deg = 180.0 / kPi;
  const Mat3d R = QuatToMat(q_wxyz);
  const double roll = std::atan2(R[7], R[8]);
  const double pitch = std::asin(std::clamp(-R[6], -1.0, 1.0));
  const double yaw = std::atan2(R[3], R[0]);
  return {roll * kRad2Deg, pitch * kRad2Deg, yaw * kRad2Deg};
}

inline Vec4d RpyDegToQuat(const Vec3d& rpy_deg) {
  constexpr double kDeg2Rad = kPi / 180.0;
  const double r = rpy_deg[0] * kDeg2Rad;
  const double p = rpy_deg[1] * kDeg2Rad;
  const double y = rpy_deg[2] * kDeg2Rad;
  const double cr = std::cos(r), sr = std::sin(r);
  const double cp = std::cos(p), sp = std::sin(p);
  const double cy = std::cos(y), sy = std::sin(y);
  const Mat3d Rz{cy, -sy, 0.0, sy, cy, 0.0, 0.0, 0.0, 1.0};
  const Mat3d Ry{cp, 0.0, sp, 0.0, 1.0, 0.0, -sp, 0.0, cp};
  const Mat3d Rx{1.0, 0.0, 0.0, 0.0, cr, -sr, 0.0, sr, cr};
  return MatToQuat(MatMul(MatMul(Rz, Ry), Rx));
}

inline Vec3d RelativeQuatRpyDeg(const Vec4d& q_robot_wxyz, const Vec4d& q_ref_wxyz) {
  const Mat3d R_robot = QuatToMat(q_robot_wxyz);
  const Mat3d R_ref = QuatToMat(q_ref_wxyz);
  const Mat3d R_rel = MatMul(MatTranspose(R_robot), R_ref);
  return QuatToRpyDeg(MatToQuat(R_rel));
}

inline Vec3d ProjectedGravityFromQuat(const Vec4d& q_wxyz) {
  const Mat3d R = QuatToMat(q_wxyz);
  return {-R[6], -R[7], -R[8]};
}

inline Vec3d RotateVecByQuat(const Vec4d& q_wxyz, const Vec3d& v) {
  return MatVecMul(QuatToMat(q_wxyz), v);
}

inline Vec4d ComputeWorldLevelQuat(const Vec3d& gravity_up_world, double* tilt_rad_out) {
  const double norm = std::sqrt(gravity_up_world[0] * gravity_up_world[0] +
                                gravity_up_world[1] * gravity_up_world[1] +
                                gravity_up_world[2] * gravity_up_world[2]);
  if (!std::isfinite(norm) || norm < 1e-6) {
    if (tilt_rad_out != nullptr) *tilt_rad_out = 0.0;
    return {1.0, 0.0, 0.0, 0.0};
  }
  const Vec3d u{gravity_up_world[0] / norm, gravity_up_world[1] / norm, gravity_up_world[2] / norm};
  const double cos_t = std::clamp(u[2], -1.0, 1.0);
  if (tilt_rad_out != nullptr) {
    *tilt_rad_out = std::acos(cos_t);
  }
  if (cos_t > -0.999999) {
    // Half-angle exact quaternion rotating unit u -> (0, 0, 1):
    //   u . e_z = u_z,  u x e_z = (u_y, -u_x, 0)
    return QuatNormalize({1.0 + cos_t, u[1], -u[0], 0.0});
  }
  return {0.0, 1.0, 0.0, 0.0};
}


// Exact F1 waist FK is exported from the bound URDF in beyond_mimic_cyclic.h.

}
