#pragma once
#include "control_module/pd_controller.h"

namespace xyber_x1_infer::rl_control_module {
// Dedicated preparation pose; ordinary pd_stand and PDController are unchanged.
class BeyondMimicStandController : public PDController {
 public:
  explicit BeyondMimicStandController(bool sim):PDController(sim){}
  void Init(const YAML::Node& cfg) override;
};
}
