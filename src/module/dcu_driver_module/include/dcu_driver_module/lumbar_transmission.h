// Copyright (c) 2023, AgiBot Inc.
// All rights reserved.

#pragma once

// c++
#include <string>

// projects
#include "dcu_driver_module/lumbar_kinematics.h"
#include "dcu_driver_module/transmission.h"

namespace xyber_x1_infer::dcu_driver_module {

class LumbarParallelTransmission : public Transmission {
 public:
  LumbarParallelTransmission(std::string name, std::string param_path, ActuatorHandle actr_left,
                             ActuatorHandle actr_right, JointHandle joint_pitch,
                             JointHandle joint_roll);

  virtual void TransformActuatorToJoint() override;
  virtual void TransformJointToActuator() override;

 private:
  lumbar::Geometry geometry_;
  lumbar::Vec2 last_joint_pos_{0.0, 0.0};
  bool has_last_joint_pos_ = false;
  JointHandle joint_roll_;
  JointHandle joint_pitch_;
  ActuatorHandle actr_left_;
  ActuatorHandle actr_right_;
};

}  // namespace xyber_x1_infer::dcu_driver_module
