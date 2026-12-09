// Copyright (c) 2023, AgiBot Inc.
// All rights reserved.
#pragma once

#include <algorithm>

namespace xyber_x1_infer::dcu_driver_module {

struct AnkleMotorGuard {
  double margin_rad{};
  double damping_nm_per_rad_s{};
  double max_brake_effort_nm{};
  // Motor-space virtual spring pulling back inward (immune to J^-T singularity collapse).
  double stiffness_nm_per_rad{};
  double max_spring_effort_nm{};

  // All values use the SDK actuator convention, including the FK endpoints.
  double ProtectEffort(double position, double velocity, double effort,
                       double lower, double upper) const {
    const double lower_distance = position - lower;
    const double upper_distance = upper - position;
    const double distance = std::min(lower_distance, upper_distance);
    if (distance >= margin_rad) return effort;

    const double outward = upper_distance < lower_distance ? 1.0 : -1.0;
    const double penetration = std::clamp(margin_rad - distance, 0.0, margin_rad);
    const double depth = penetration / margin_rad;
    const double weight = depth * depth * (3.0 - 2.0 * depth);
    const double outward_effort = std::max(0.0, outward * effort);
    const double brake = std::min(max_brake_effort_nm,
                                  damping_nm_per_rad_s * std::max(0.0, outward * velocity));
    const double spring = std::min(max_spring_effort_nm, stiffness_nm_per_rad * penetration);
    return effort - outward * (weight * (outward_effort + brake) + spring);
  }
};

}  // namespace xyber_x1_infer::dcu_driver_module
