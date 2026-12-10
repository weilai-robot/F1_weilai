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
  if(model["format"].as<std::string>()!="f1_beyondmimic_deploy_v1"||model["initial_support_index"].as<int>()!=0)
    throw std::runtime_error("BM stand requires the support0 deployment package");
  auto names=model["joint_names"].as<std::vector<std::string>>();
  if(names.size()!=bm::J||std::set<std::string>(names.begin(),names.end()).size()!=bm::J)
    throw std::runtime_error("BM stand requires29 unique package joint names");
  bm::CyclicGait gait((dir/model["gait_file"].as<std::string>()).string(),model["anchor_body_index"].as<size_t>());
  gait.reset(0);const auto target=gait.reference().q;
  const auto declared=model["support0_joint_pos"].as<std::vector<float>>();
  if(declared.size()!=bm::J||gait.phase()!=model["support0_frame"].as<float>())
    throw std::runtime_error("BM preparation support-frame binding mismatch");
  for(size_t i=0;i<bm::J;++i)if(!std::isfinite(target[i])||target[i]!=declared[i])throw std::runtime_error("BM preparation pose differs from gait support0");
  YAML::Node cfg=YAML::Clone(input);
  cfg["joint_list"]=names;
  cfg["init_state"]=model["support0_joint_pos"];
  cfg["stiffness"]=model["kp"];cfg["damping"]=model["pd_kd"];
  cfg["is_keep_controller"]=false;
  for(const auto* key:{"stiffness","damping"}){
    auto values=cfg[key].as<std::vector<double>>();
    if(values.size()!=bm::J)throw std::runtime_error("Invalid BM preparation PD table");
    for(double value:values)if(!std::isfinite(value)||value<0)throw std::runtime_error("Invalid BM preparation gain");
  }
  PDController::Init(cfg);
  AIMRT_INFO("[BM stand]29-joint preparation pose from support0 frame {}",model["support0_frame"].as<int>());
}
}
