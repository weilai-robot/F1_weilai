#include "control_module/beyond_mimic_stand_controller.h"
#include "control_module/beyond_mimic_cyclic.h"
#include "control_module/beyond_mimic_sha256.h"
#include "control_module/global.h"
#include <filesystem>
#include <set>

namespace xyber_x1_infer::rl_control_module {
void BeyondMimicStandController::Init(const YAML::Node& input){
  namespace bm=beyond_mimic;
  const std::filesystem::path dir(input["package_dir"].as<std::string>());
  const auto manifest=YAML::LoadFile((dir/"manifest.json").string());
  for(const auto* file:{"deploy.yaml","gait.bin"})
    if(bm::sha256_file((dir/file).string())!=manifest["files"][file].as<std::string>())
      throw std::runtime_error(std::string("BM preparation package SHA mismatch: ")+file);
  const auto model=YAML::LoadFile((dir/"deploy.yaml").string());
  if(model["format"].as<std::string>()!="f1_beyondmimic_deploy_v1")
    throw std::runtime_error("Unsupported BM stand deployment package");
  const auto support=model["initial_support_index"].as<size_t>();
  auto names=model["joint_names"].as<std::vector<std::string>>();
  if(names.size()!=bm::J||std::set<std::string>(names.begin(),names.end()).size()!=bm::J)
    throw std::runtime_error("BM stand requires29 unique package joint names");
  bm::CyclicGait gait((dir/model["gait_file"].as<std::string>()).string(),model["anchor_body_index"].as<size_t>());
  gait.reset(support);
  const auto target=gait.reference().q;
  YAML::Node cfg=YAML::Clone(input);
  cfg["joint_list"]=names;
  cfg["init_state"]=std::vector<double>(target.begin(),target.end());
  cfg["stiffness"]=model["kp"];cfg["damping"]=model["pd_kd"];
  cfg["is_keep_controller"]=false;
  for(const auto* key:{"stiffness","damping"}){
    auto values=cfg[key].as<std::vector<double>>();
    if(values.size()!=bm::J)throw std::runtime_error("Invalid BM preparation PD table");
    for(double value:values)if(!std::isfinite(value)||value<0)throw std::runtime_error("Invalid BM preparation gain");
  }
  PDController::Init(cfg);
  AIMRT_INFO("[BM stand]29-joint preparation pose from support{} frame {}",support,gait.phase());
}
}
