// Copyright (c) 2023, AgiBot Inc.
// All rights reserved.
#pragma once
#include <array>
#include <memory>
#include "dcu_driver_module/ankle_kinematics.h"
#include "dcu_driver_module/transmission.h"

namespace xyber_x1_infer::dcu_driver_module {
struct AnkleModel;
// Read-only IK-derived motor margin for controller diagnostics; never clips targets.
class AnkleMarginMonitor {
 public:
  explicit AnkleMarginMonitor(const std::string& path);
  double Margin(const ankle::Vec2& pitch_roll, bool is_left) const;
 private:
  std::shared_ptr<const AnkleModel> model_;
};

// Restricts policy targets to the published map and the simulated joint limits.
class AnkleTargetLimiter {
 public:
  AnkleTargetLimiter(const std::string& path, double joint_limit_rad, double margin_rad);
  ankle::Vec2 Limit(const ankle::Vec2& pitch_roll, bool is_left) const;

 private:
  bool Supports(const ankle::Vec2& pitch_roll, bool is_left) const;

  std::shared_ptr<const AnkleModel> model_;
  double joint_limit_rad_;
  double margin_rad_;
};

// New F1 geometry only; existing derived-class registration signatures remain.
class AnkleParallelTransmission : public Transmission {
 public:
  void TransformActuatorToJoint() override;
  void TransformJointToActuator() override;

  struct MotorBounds {
    const DataSpace* data;
    double lower;
    double upper;
  };
  std::array<MotorBounds, 2> GetMotorBounds() const;

 protected:
  AnkleParallelTransmission(std::string name, std::string path, bool is_left,
                            ActuatorHandle motor5, ActuatorHandle motor6,
                            JointHandle joint_pitch, JointHandle joint_roll);
 private:
  std::shared_ptr<const AnkleModel> model_;
  bool is_left_;
  ActuatorHandle motor5_, motor6_;
  JointHandle joint_pitch_, joint_roll_;
};

class LeftAnkleParallelTransmission : public AnkleParallelTransmission {
 public:
  LeftAnkleParallelTransmission(std::string name, std::string param_path,
                                ActuatorHandle actr_left, ActuatorHandle actr_right,
                                JointHandle joint_pitch, JointHandle joint_roll);
};

class RightAnkleParallelTransmission : public AnkleParallelTransmission {
 public:
  RightAnkleParallelTransmission(std::string name, std::string param_path,
                                 ActuatorHandle actr_left, ActuatorHandle actr_right,
                                 JointHandle joint_pitch, JointHandle joint_roll);
};
}  // namespace xyber_x1_infer::dcu_driver_module
