#include "control_module/beyond_mimic_controller.h"
#include "control_module/global.h"
#include "control_module/beyond_mimic_sha256.h"
#include <filesystem>
#include <iomanip>
#include <sstream>
#include <unordered_set>

namespace xyber_x1_infer::rl_control_module {
namespace bm=beyond_mimic;
namespace {
bm::Joints Table(const YAML::Node& cfg,const char* name){
  auto values=cfg[name].as<std::vector<float>>();
  if(values.size()!=bm::J)throw std::runtime_error(std::string("BM table length: ")+name);
  bm::Joints out{};std::copy(values.begin(),values.end(),out.begin());return out;
}
size_t JointIndex(const std::vector<std::string>& names,const std::string& name){
  auto it=std::find(names.begin(),names.end(),name);
  if(it==names.end())throw std::runtime_error("Missing BM joint: "+name);
  return size_t(it-names.begin());
}
int64_t WallNs(){return std::chrono::duration_cast<std::chrono::nanoseconds>(
  std::chrono::system_clock::now().time_since_epoch()).count();}
}

void BeyondMimicController::Init(const YAML::Node& node){
  const auto dir=std::filesystem::path(node["package_dir"].as<std::string>());
  const auto manifest=YAML::LoadFile((dir/"manifest.json").string());
  for(const auto* file:{"deploy.yaml","gait.bin","policy.onnx"})
    if(bm::sha256_file((dir/file).string())!=manifest["files"][file].as<std::string>())
      throw std::runtime_error(std::string("BM package SHA mismatch: ")+file);
  auto cfg=YAML::LoadFile((dir/"deploy.yaml").string());
  if(cfg["format"].as<std::string>()!="f1_beyondmimic_deploy_v1"||
     cfg["actor_observation_contract"]["dimension"].as<int>()!=616||
     cfg["actor_observation_contract"]["history_layout"].as<std::string>()!="term_major_oldest_to_newest"||
     cfg["software_lpf"].as<bool>()||node["decimation"].as<int>()!=20)
    throw std::runtime_error("Unsupported BeyondMimic deployment contract");
  joint_names_=cfg["joint_names"].as<std::vector<std::string>>();
  if(joint_names_.size()!=bm::J||std::set<std::string>(joint_names_.begin(),joint_names_.end()).size()!=bm::J)
    throw std::runtime_error("BM requires29 unique named joints");
  config_.default_q=Table(cfg,"default_joint_pos");config_.scale=Table(cfg,"action_scale");
  config_.kp=Table(cfg,"kp");config_.kd=Table(cfg,"pd_kd");
  config_.lower=Table(cfg,"joint_lower");config_.upper=Table(cfg,"joint_upper");config_.validate();
  if(cfg["waist_chain"].size()!=3)throw std::runtime_error("Missing exact checkpoint URDF waist chain");
  for(size_t i=0;i<3;++i){
    for(const auto* key:{"origin_rpy","axis"}){
      auto v=cfg["waist_chain"][i][key].as<std::vector<double>>();
      if(v.size()!=3)throw std::runtime_error("Invalid waist chain vector");
      for(double x:v)if(!std::isfinite(x))throw std::runtime_error("Invalid waist geometry");
      auto& dst=std::string(key)=="axis"?config_.waist[i].axis:config_.waist[i].rpy;
      std::copy(v.begin(),v.end(),dst.begin());
    }
  }
  lumbar_={JointIndex(joint_names_,"lumbar_yaw_joint"),JointIndex(joint_names_,"lumbar_roll_joint"),JointIndex(joint_names_,"lumbar_pitch_joint")};
  ankles_={JointIndex(joint_names_,"left_ankle_pitch_joint"),JointIndex(joint_names_,"left_ankle_roll_joint"),
           JointIndex(joint_names_,"right_ankle_pitch_joint"),JointIndex(joint_names_,"right_ankle_roll_joint")};
  for(size_t i:ankles_)parallel_[i]=true;
  core_=std::make_unique<bm::PolicyCore>(config_);
  gait_=std::make_unique<bm::CyclicGait>((dir/cfg["gait_file"].as<std::string>()).string(),cfg["anchor_body_index"].as<size_t>());
  policy_=std::make_unique<bm::OnnxPolicy>((dir/cfg["policy_file"].as<std::string>()).string());
  support_=cfg["initial_support_index"].as<size_t>();
  if(support_!=0)throw std::runtime_error("Owner selected initial support0");
  gait_->reset(support_);support0_target_=gait_->reference().q;
  if(gait_->phase()!=cfg["support0_frame"].as<float>()||
     bm::max_joint_error(support0_target_,Table(cfg,"support0_joint_pos"))!=0)
    throw std::runtime_error("BM entry pose differs from gait support0");
  entry_pose_tolerance_rad_=node["entry_pose_tolerance_rad"].as<double>();
  if(!std::isfinite(entry_pose_tolerance_rad_)||entry_pose_tolerance_rad_<=0)
    throw std::runtime_error("Invalid BM entry pose tolerance");
  deadzone_=node["command_deadzone"].as<double>();cmd_timeout_s_=node["command_timeout_s"].as<double>();
  timeout_s_=node["feedback_timeout_s"].as<double>();handover_s_=node["handover_duration_s"].as<double>();
  if(!std::isfinite(deadzone_)||!std::isfinite(timeout_s_)||!std::isfinite(cmd_timeout_s_)||!std::isfinite(handover_s_)||
     deadzone_<0||deadzone_>=gait_->max_speed()||timeout_s_<=0||cmd_timeout_s_<=0||handover_s_<0)
    throw std::runtime_error("Invalid BM timing/command configuration");
  auto imu=node["imu_conf"];
  if(imu["frame"].as<std::string>()!="torso")throw std::runtime_error("F1 body IMU must be torso");
  const auto sensor_frame=imu["sensor_coordinates"].as<std::string>();
  if(sensor_frame!="torso_zero_base_aligned"&&sensor_frame!="lumbar_pitch_link")throw std::runtime_error("Explicit IMU coordinates required");
  imu_is_anchor_=sensor_frame=="lumbar_pitch_link";
  if(imu["mount_rpy_deg"]){
    const auto mount=imu["mount_rpy_deg"].as<std::vector<double>>();
    if(mount.size()!=3||std::any_of(mount.begin(),mount.end(),[](double v){return !std::isfinite(v)||v!=0;}))
      throw std::runtime_error("Nonzero IMU mount correction needs an explicit verified sensor-frame adapter");
  }
  auto_level_=imu["auto_level_from_accel"].as<bool>();compensate_gyro_=imu["compensate_gyro"].as<bool>();
  max_level_tilt_=imu["auto_level_max_tilt_rad"].as<double>();
  max_level_gyro_=imu["auto_level_max_gyro"].as<double>();max_tilt_=imu["max_tilt_rad"].as<double>();
  auto bias=imu["gyro_bias"].as<std::vector<double>>();
  if(bias.size()!=3)throw std::runtime_error("Invalid gyro bias");std::copy(bias.begin(),bias.end(),gyro_bias_.begin());
  if(!compensate_gyro_||!std::isfinite(max_level_tilt_)||!std::isfinite(max_level_gyro_)||!std::isfinite(max_tilt_)||
     max_level_tilt_<=0||max_level_gyro_<=0)throw std::runtime_error("Invalid IMU/FK protection configuration");
  for(double v:gyro_bias_)if(!std::isfinite(v))throw std::runtime_error("Invalid gyro bias");
  auto safe=node["lumbar_safety_conf"];
  if(!safe["enabled"].as<bool>())throw std::runtime_error("BM lumbar guard must stay enabled");
  pitch_min_=safe["pitch_min"].as<double>();pitch_max_=safe["pitch_max"].as<double>();
  roll_min_=safe["roll_min"].as<double>();roll_max_=safe["roll_max"].as<double>();
  lumbar_limit_=safe["consecutive_limit"].as<size_t>();
  if(!std::isfinite(pitch_min_)||!std::isfinite(pitch_max_)||!std::isfinite(roll_min_)||!std::isfinite(roll_max_)||
     pitch_min_>=pitch_max_||roll_min_>=roll_max_||lumbar_limit_==0||max_tilt_<=0)
    throw std::runtime_error("Invalid hardware safety settings");
  ankle_audit_=std::make_unique<dcu_driver_module::AnkleMarginMonitor>(node["ankle_map_file"].as<std::string>());
  diag_enabled_=node["diag_conf"]["enabled"].as<bool>();diag_dir_=node["diag_conf"]["output_dir"].as<std::string>();
  if(diag_enabled_){worker_running_.store(true);worker_=std::thread([this]{WriterLoop();});}
  RestartController();
  AIMRT_INFO("[BM] normalized616->29, policy50Hz, support0, software LPF disabled; policy={}",(dir/"policy.onnx").string());
}

bool BeyondMimicController::CanEnter(std::string* reason)const{
  const auto reject=[reason](const std::string& text){if(reason)*reason=text;return false;};
  const auto now=Clock::now();bm::Joints q;
  {std::shared_lock<std::shared_mutex> lock(joint_state_mutex_);
    if(!joint_ready_||std::chrono::duration<double>(now-joint_time_).count()>timeout_s_)
      return reject("Missing/stale named joint feedback");
    q=snapshot_.q;}
  {std::shared_lock<std::shared_mutex> lock(imu_mutex_);
    if(!imu_ready_||std::chrono::duration<double>(now-imu_time_).count()>timeout_s_)
      return reject("Missing/stale IMU feedback");}
  const double error=bm::max_joint_error(q,support0_target_);
  if(error>entry_pose_tolerance_rad_){
    std::ostringstream text;text<<"support0 max joint error "<<error<<" rad exceeds "<<entry_pose_tolerance_rad_<<" rad; remain in bm_stand";
    return reject(text.str());
  }
  return true;
}
void BeyondMimicController::RestartController(){
  tick_=0;fault_=0;lumbar_hits_=0;first_=true;has_handover_=false;handover_ticks_=0;
  diag_staged_=false;level_q_={1,0,0,0};core_->reset();gait_->reset(support_);
  // An old velocity command must not cause an immediate restart on re-entry.
  std::unique_lock<std::shared_mutex> lock(joy_mutex_);joy_data_=geometry_msgs::msg::Twist{};cmd_time_=Clock::time_point{};
}
void BeyondMimicController::SetCmdData(geometry_msgs::msg::Twist cmd){
  std::unique_lock<std::shared_mutex> lock(joy_mutex_);joy_data_=cmd;cmd_time_=Clock::now();
}
void BeyondMimicController::SetImuData(sensor_msgs::msg::Imu imu){
  {std::unique_lock<std::shared_mutex> lock(imu_mutex_);imu_data_=imu;imu_time_=Clock::now();imu_ready_=true;}
  if(!auto_level_)return;
  bm::Vec4d q{imu.orientation.w,imu.orientation.x,imu.orientation.y,imu.orientation.z};
  bm::Vec3d a{imu.linear_acceleration.x,imu.linear_acceleration.y,imu.linear_acceleration.z};
  double n=0,gn=0,qn=0;for(size_t i=0;i<3;++i)n+=a[i]*a[i];
  const bm::Vec3d w{imu.angular_velocity.x-gyro_bias_[0],imu.angular_velocity.y-gyro_bias_[1],imu.angular_velocity.z-gyro_bias_[2]};
  for(double v:w)gn+=v*v;for(double v:q)qn+=v*v;n=std::sqrt(n);
  if(!std::isfinite(n)||n<8.5||n>11.2||!std::isfinite(gn)||std::sqrt(gn)>max_level_gyro_||!std::isfinite(qn)||qn<.25)return;
  for(auto& v:a)v/=n;
  std::lock_guard<std::mutex> lock(level_mutex_);
  level_samples_[level_head_]={Clock::now(),bm::RotateVecByQuat(q,a)};
  level_head_=(level_head_+1)%level_samples_.size();level_count_=std::min(level_count_+1,level_samples_.size());
}
void BeyondMimicController::SetJointStateData(sensor_msgs::msg::JointState state,const std::unordered_map<std::string,int>&){
  std::unique_lock<std::shared_mutex> lock(joint_state_mutex_);joint_ready_=false;
  bm::Joints q{},dq{};
  try{bm::reorder_joints(joint_names_,state.name,state.position,state.velocity,q,dq);}
  catch(const std::exception&){return;}
  snapshot_.q=q;snapshot_.dq=dq;joint_time_=Clock::now();joint_ready_=true;
}
void BeyondMimicController::InitializeLevel(){
  if(!auto_level_)return;
  bm::Vec3d sum{};size_t count=0;const auto now=Clock::now();
  {std::lock_guard<std::mutex> lock(level_mutex_);
    for(size_t i=0;i<level_count_;++i)if(std::chrono::duration<double>(now-level_samples_[i].time).count()<=2){
      for(size_t k=0;k<3;++k)sum[k]+=level_samples_[i].up[k];++count;}}
  if(count==0){AIMRT_WARN("[BM] No stationary accel samples; retaining raw IMU world frame");return;}
  double tilt=0;auto level=bm::ComputeWorldLevelQuat(sum,&tilt);
  if(tilt<=max_level_tilt_)level_q_=level;
  else AIMRT_WARN("[BM] Auto-level rejected by measured tilt cap: {}",tilt);
}
void BeyondMimicController::SetTransitionStartCommand(const my_ros2_proto::msg::JointCommand& prev,int32_t frequency){
  if(frequency!=1000)throw std::runtime_error("BM requires1000Hz control");
  if(prev.position.size()!=prev.name.size()||prev.stiffness.size()!=prev.name.size()||
     prev.damping.size()!=prev.name.size()||prev.effort.size()!=prev.name.size())return;
  handover_=prev;has_handover_=true;handover_ticks_=uint64_t(std::llround(handover_s_*frequency));
  for(const auto& name:joint_names_)if(std::find(prev.name.begin(),prev.name.end(),name)==prev.name.end()){has_handover_=false;return;}
}
void BeyondMimicController::Fail(int code,const char* why){
  if(fault_==0){fault_=code;AIMRT_ERROR("[BM] Latched fault {}: {}",code,why);}
}
void BeyondMimicController::Update(){
  const auto now=Clock::now();bool ready=false;
  {std::shared_lock<std::shared_mutex> lock(joint_state_mutex_);
    ready=joint_ready_&&std::chrono::duration<double>(now-joint_time_).count()<=timeout_s_;}
  {std::shared_lock<std::shared_mutex> lock(imu_mutex_);raw_imu_=imu_data_;
    ready=ready&&imu_ready_&&std::chrono::duration<double>(now-imu_time_).count()<=timeout_s_;}
  if(!ready){if(!first_)Fail(1,"Missing/stale feedback");diag_staged_=tick_%20==0;++tick_;return;}
  // Take a coherent named-joint snapshot; callbacks never mutate the RT snapshot used below.
  bm::Snapshot measured;
  {std::shared_lock<std::shared_mutex> lock(joint_state_mutex_);measured.q=snapshot_.q;measured.dq=snapshot_.dq;}
  try{
    if(first_&&bm::max_joint_error(measured.q,support0_target_)>entry_pose_tolerance_rad_)
      Fail(5,"Support0 pose changed after entry check");
    bm::Vec4d torso{raw_imu_.orientation.w,raw_imu_.orientation.x,raw_imu_.orientation.y,raw_imu_.orientation.z};
    bm::Vec3d gyro{raw_imu_.angular_velocity.x-gyro_bias_[0],raw_imu_.angular_velocity.y-gyro_bias_[1],raw_imu_.angular_velocity.z-gyro_bias_[2]};
    double norm=0;for(double v:torso){if(!std::isfinite(v))throw std::runtime_error("Invalid IMU quaternion");norm+=v*v;}
    if(norm<.25||norm>2.25)throw std::runtime_error("Invalid IMU norm");
    for(double v:gyro)if(!std::isfinite(v))throw std::runtime_error("Invalid gyro");
    if(first_)InitializeLevel();
    measured.torso=bm::QuatNormalize(bm::QuatMul(level_q_,torso));bm::Vec4d pelvis;
    if(!imu_is_anchor_)bm::torso_sensor_to_anchor(config_,measured.torso,gyro);
    bm::pelvis_from_anchor(config_,measured.torso,gyro,
      {measured.q[lumbar_[0]],measured.q[lumbar_[1]],measured.q[lumbar_[2]]},
      {measured.dq[lumbar_[0]],measured.dq[lumbar_[1]],measured.dq[lumbar_[2]]},pelvis,measured.pelvis_w);
    const bool limit=measured.q[lumbar_[2]]<=pitch_min_||measured.q[lumbar_[2]]>=pitch_max_||
      measured.q[lumbar_[1]]<=roll_min_||measured.q[lumbar_[1]]>=roll_max_;
    lumbar_hits_=limit?lumbar_hits_+1:0;
    if(lumbar_hits_>=lumbar_limit_)Fail(2,"Measured lumbar hard limit (zero all torque)");
    if(bm::TiltAngleFromQuat(pelvis)>max_tilt_)Fail(3,"Pelvis tilt cutoff");
    if(fault_==0&&(first_||tick_%20==0)){
      if(!first_)gait_->step();
      else tick_=0; // first inference starts a complete20ms sample/hold interval
      {std::shared_lock<std::shared_mutex> lock(joy_mutex_);
        requested_vx_=std::chrono::duration<double>(now-cmd_time_).count()>cmd_timeout_s_?0:joy_data_.linear.x;}
      if(first_||(has_handover_&&tick_<handover_ticks_))requested_vx_=0;
      if(!std::isfinite(requested_vx_))throw std::runtime_error("Nonfinite velocity command");
      requested_vx_=std::clamp(requested_vx_,0.0,double(gait_->max_speed()));
      gait_->request(float(requested_vx_),requested_vx_>=deadzone_);
      auto obs=core_->observe(measured,gait_->reference());core_->accept(policy_->run(obs));
      first_=false;diag_staged_=true;
    }
    // This RT-owned copy is separate from the callback-owned snapshot_.q/dq.
    staging_.q=measured.q;staging_.dq=measured.dq;staging_.pelvis_w=measured.pelvis_w;
  }catch(const std::exception& e){Fail(4,e.what());}
  if(fault_&&tick_%20==0)diag_staged_=true;
  ++tick_;
}
my_ros2_proto::msg::JointCommand BeyondMimicController::GetJointCmdData(){
  my_ros2_proto::msg::JointCommand out;out.name=joint_names_;
  out.position.resize(bm::J);out.velocity.resize(bm::J);out.effort.resize(bm::J);
  out.stiffness.resize(bm::J);out.damping.resize(bm::J);
  const auto base=bm::commands(config_,core_->target(),staging_.q,staging_.dq,parallel_,fault_);
  const double w=handover_ticks_?std::clamp(double(tick_)/handover_ticks_,0.0,1.0):1.0;
  for(size_t i=0;i<bm::J;++i){
    const double q=staging_.q[i],dq=staging_.dq[i];
    if(fault_){out.position[i]=base.position[i];out.effort[i]=base.effort[i];out.stiffness[i]=base.kp[i];out.damping[i]=base.kd[i];continue;}
    if(first_){
      if(has_handover_){size_t k=JointIndex(handover_.name,joint_names_[i]);out.position[i]=handover_.position[k];
        out.stiffness[i]=handover_.stiffness[k];out.damping[i]=handover_.damping[k];out.effort[i]=handover_.effort[k];}
      continue;
    }
    double pos=core_->target()[i],kp=config_.kp[i],kd=config_.kd[i];
    if(parallel_[i]){
      double tau=base.effort[i];
      if(has_handover_&&w<1){size_t k=JointIndex(handover_.name,joint_names_[i]);
        const double start=handover_.effort[k]+handover_.stiffness[k]*(handover_.position[k]-q)-handover_.damping[k]*dq;
        tau=start*(1-w)+tau*w;}
      out.effort[i]=tau; // pure joint torque, no duplicate software filter
    }else{
      if(has_handover_&&w<1){size_t k=JointIndex(handover_.name,joint_names_[i]);
        pos=handover_.position[k]*(1-w)+pos*w;kp=handover_.stiffness[k]*(1-w)+kp*w;kd=handover_.damping[k]*(1-w)+kd*w;
        out.effort[i]=handover_.effort[k]*(1-w);}
      out.position[i]=pos;out.stiffness[i]=kp;out.damping[i]=kd;
    }
  }
  CaptureDiag(out);return out;
}
void BeyondMimicController::SetLoggingActive(bool active){
  session_.store(active?uint64_t(WallNs()):0,std::memory_order_release);
}
void BeyondMimicController::CaptureDiag(const my_ros2_proto::msg::JointCommand& out){
  if(!diag_enabled_||!diag_staged_)return;diag_staged_=false;
  const uint64_t id=session_.load(std::memory_order_acquire);if(!id)return;
  size_t w=write_.load(std::memory_order_relaxed),next=(w+1)%kRing;
  if(next==read_.load(std::memory_order_acquire)){++dropped_;return;}
  auto& f=ring_[w];f=staging_;f.session=id;f.stamp=WallNs();f.tick=tick_;f.fault=fault_;
  f.phase=gait_->phase();f.rate=gait_->rate();f.cmd=requested_vx_;f.target=core_->target();f.action=core_->action();
  f.imu={raw_imu_.orientation.w,raw_imu_.orientation.x,raw_imu_.orientation.y,raw_imu_.orientation.z};
  f.gyro={raw_imu_.angular_velocity.x,raw_imu_.angular_velocity.y,raw_imu_.angular_velocity.z};
  f.accel={raw_imu_.linear_acceleration.x,raw_imu_.linear_acceleration.y,raw_imu_.linear_acceleration.z};
  for(size_t i=0;i<bm::J;++i)f.effort[i]=float(out.effort[i]);
  f.margin_l=ankle_audit_->Margin({f.q[ankles_[0]],f.q[ankles_[1]]},true);
  f.margin_r=ankle_audit_->Margin({f.q[ankles_[2]],f.q[ankles_[3]]},false);
  write_.store(next,std::memory_order_release);
}
void BeyondMimicController::StopLoggingWorker(){worker_running_.store(false);if(worker_.joinable())worker_.join();}
void BeyondMimicController::WriterLoop(){
  try{
    DataFileLogger logger;uint64_t current=0;std::filesystem::create_directories(diag_dir_);
    while(worker_running_.load()||read_.load()!=write_.load()){
      size_t r=read_.load(std::memory_order_relaxed);
      if(r==write_.load(std::memory_order_acquire)){
        if(session_.load()==0&&logger.IsOpen()){logger.Close();current=0;}
        std::this_thread::sleep_for(std::chrono::milliseconds(10));continue;
      }
      const Sample f=ring_[r];read_.store((r+1)%kRing,std::memory_order_release);
      if(f.session!=current){
        logger.Close();current=f.session;
        auto path=std::filesystem::path(diag_dir_)/("bm_walk_"+std::to_string(current)+".csv");
        if(!logger.Open(path.string(),false,true))throw std::runtime_error("Cannot open BM diagnostics");
        std::ostringstream h;h<<"timestamp_ns,tick,fault,phase,rate,cmd_vx,ankle_ik_motor_margin_l,ankle_ik_motor_margin_r";
        for(const auto* n:{"raw_imu_w","raw_imu_x","raw_imu_y","raw_imu_z","gyro_x","gyro_y","gyro_z","accel_x","accel_y","accel_z","pelvis_wx","pelvis_wy","pelvis_wz"})h<<','<<n;
        for(const auto& n:joint_names_)h<<",q_"<<n<<",dq_"<<n<<",q_des_"<<n<<",raw_action_"<<n<<",effort_"<<n;
        logger.WriteTextLine(h.str());
      }
      std::ostringstream s;s<<std::setprecision(9)<<f.stamp<<','<<f.tick<<','<<f.fault<<','<<f.phase<<','<<f.rate<<','<<f.cmd<<','<<f.margin_l<<','<<f.margin_r;
      for(double v:f.imu)s<<','<<v;for(double v:f.gyro)s<<','<<v;for(double v:f.accel)s<<','<<v;for(double v:f.pelvis_w)s<<','<<v;
      for(size_t i=0;i<bm::J;++i)s<<','<<f.q[i]<<','<<f.dq[i]<<','<<f.target[i]<<','<<f.action[i]<<','<<f.effort[i];
      logger.WriteTextLine(s.str());
    }
    logger.WriteTextLine("# dropped_frames="+std::to_string(dropped_.load()));logger.Close();
  }catch(const std::exception& e){AIMRT_ERROR("[BM] Diagnostic worker stopped: {}",e.what());}
}
}
