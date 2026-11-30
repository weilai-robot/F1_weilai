// Copyright (c) 2023, AgiBot Inc.
// All rights reserved.

#include "dcu_driver_module/lumbar_transmission.h"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace xyber_x1_infer::dcu_driver_module {

namespace {

constexpr double kResidualTolerance = 1.0e-7;

void Require(bool condition, const char* message) {
  if (!condition) throw std::runtime_error(message);
}

bool Finite(const lumbar::Vec2& v) { return std::isfinite(v[0]) && std::isfinite(v[1]); }

double MaxAbs(const lumbar::Vec2& v) { return std::max(std::abs(v[0]), std::abs(v[1])); }

void CheckActuator(const ActuatorHandle& motor) {
  Require(motor.handle && (motor.direction == 1.0 || motor.direction == -1.0),
          "Invalid lumbar actuator binding/direction");
}

lumbar::Vec2 ReadMotorPosition(const ActuatorHandle& left, const ActuatorHandle& right) {
  return {left.handle->state.position * left.direction,
          right.handle->state.position * right.direction};
}

}  // namespace

LumbarParallelTransmission::LumbarParallelTransmission(
    std::string name, std::string /*param_path*/, ActuatorHandle actr_left,
    ActuatorHandle actr_right, JointHandle joint_pitch, JointHandle joint_roll)
    : Transmission(std::move(name)),
      geometry_(lumbar::default_f1_geometry()),
      joint_roll_(joint_roll),
      joint_pitch_(joint_pitch),
      actr_left_(actr_left),
      actr_right_(actr_right) {
  CheckActuator(actr_left_);
  CheckActuator(actr_right_);
  Require(actr_left_.handle != actr_right_.handle && joint_pitch_.handle && joint_roll_.handle &&
              joint_pitch_.handle != joint_roll_.handle,
          "Invalid lumbar joint/actuator binding");
}

void LumbarParallelTransmission::TransformActuatorToJoint() {
  const auto motor_pos = ReadMotorPosition(actr_left_, actr_right_);
  const lumbar::Vec2 motor_vel{actr_left_.handle->state.velocity * actr_left_.direction,
                               actr_right_.handle->state.velocity * actr_right_.direction};
  const lumbar::Vec2 motor_effort{actr_left_.handle->state.effort * actr_left_.direction,
                                  actr_right_.handle->state.effort * actr_right_.direction};
  Require(Finite(motor_pos) && Finite(motor_vel) && Finite(motor_effort),
          "Non-finite lumbar actuator feedback");

  const auto joint_pos =
      lumbar::forward_position(geometry_, motor_pos, has_last_joint_pos_ ? &last_joint_pos_ : nullptr);
  const auto j = lumbar::jacobian(geometry_, joint_pos, motor_pos);
  const auto joint_vel = lumbar::motor_to_joint_velocity(j, motor_vel);
  const auto joint_effort = lumbar::motor_to_joint_torque(j, motor_effort);
  Require(Finite(joint_pos) && Finite(joint_vel) && Finite(joint_effort),
          "Non-finite lumbar joint feedback");

  last_joint_pos_ = joint_pos;
  has_last_joint_pos_ = true;

  joint_pitch_.handle->state.position = joint_pos[0];
  joint_pitch_.handle->state.velocity = joint_vel[0];
  joint_pitch_.handle->state.effort = joint_effort[0];

  joint_roll_.handle->state.position = joint_pos[1];
  joint_roll_.handle->state.velocity = joint_vel[1];
  joint_roll_.handle->state.effort = joint_effort[1];
}

void LumbarParallelTransmission::TransformJointToActuator() {
  const lumbar::Vec2 desired_q{joint_pitch_.handle->cmd.position, joint_roll_.handle->cmd.position};
  const lumbar::Vec2 desired_vel{joint_pitch_.handle->cmd.velocity,
                                 joint_roll_.handle->cmd.velocity};
  const lumbar::Vec2 desired_effort{joint_pitch_.handle->cmd.effort,
                                    joint_roll_.handle->cmd.effort};
  const lumbar::Vec2 desired_kp{joint_pitch_.handle->cmd.kp, joint_roll_.handle->cmd.kp};
  const lumbar::Vec2 desired_kd{joint_pitch_.handle->cmd.kd, joint_roll_.handle->cmd.kd};
  Require(Finite(desired_q) && Finite(desired_vel) && Finite(desired_effort) &&
              Finite(desired_kp) && Finite(desired_kd),
          "Non-finite lumbar joint command");
  Require(desired_kp[0] >= 0.0 && desired_kp[1] >= 0.0 && desired_kd[0] >= 0.0 &&
              desired_kd[1] >= 0.0,
          "Negative lumbar MIT gain");

  const auto desired_m = lumbar::inverse_position(geometry_, desired_q);
  Require(MaxAbs(lumbar::constraint_residual(geometry_, desired_q, desired_m)) <=
              kResidualTolerance,
          "Lumbar IK violates rod length constraint");

  // Compute Jacobian at measured pose when available, matching AnkleParallelTransmission.
  const auto measured_m = ReadMotorPosition(actr_left_, actr_right_);
  const auto measured_q = lumbar::forward_position(
      geometry_, measured_m, has_last_joint_pos_ ? &last_joint_pos_ : nullptr);
  const auto j = lumbar::jacobian(geometry_, measured_q, measured_m);

  const auto motor_vel = lumbar::joint_to_motor_velocity(j, desired_vel);
  const auto motor_effort = lumbar::joint_to_motor_torque(j, desired_effort);
  const auto motor_kp = lumbar::joint_to_motor_diagonal_gain(j, desired_kp);
  const auto motor_kd = lumbar::joint_to_motor_diagonal_gain(j, desired_kd);
  Require(Finite(desired_m) && Finite(motor_vel) && Finite(motor_effort) && Finite(motor_kp) &&
              Finite(motor_kd),
          "Non-finite lumbar motor command");

  last_joint_pos_ = measured_q;
  has_last_joint_pos_ = true;

  actr_left_.handle->cmd.position = desired_m[0] * actr_left_.direction;
  actr_left_.handle->cmd.velocity = motor_vel[0] * actr_left_.direction;
  actr_left_.handle->cmd.effort = motor_effort[0] * actr_left_.direction;
  actr_left_.handle->cmd.kp = motor_kp[0];
  actr_left_.handle->cmd.kd = motor_kd[0];

  actr_right_.handle->cmd.position = desired_m[1] * actr_right_.direction;
  actr_right_.handle->cmd.velocity = motor_vel[1] * actr_right_.direction;
  actr_right_.handle->cmd.effort = motor_effort[1] * actr_right_.direction;
  actr_right_.handle->cmd.kp = motor_kp[1];
  actr_right_.handle->cmd.kd = motor_kd[1];
}

}  // namespace xyber_x1_infer::dcu_driver_module
