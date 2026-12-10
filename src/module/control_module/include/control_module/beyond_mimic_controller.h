#pragma once
#include "control_module/controller_base.h"
#include "control_module/beyond_mimic_policy.h"
#include "control_module/data_file_logger.h"
#include "dcu_driver_module/ankle_transmission.h"
#include <atomic>
#include <chrono>
#include <thread>

namespace xyber_x1_infer::rl_control_module {
class BeyondMimicController : public ControllerBase {
 public:
  explicit BeyondMimicController(bool sim):ControllerBase(sim){}
  ~BeyondMimicController()override{StopLoggingWorker();}
  void Init(const YAML::Node&)override;
  void RestartController()override;
  bool CanEnter(std::string* reason=nullptr)const override;
  void SetCmdData(geometry_msgs::msg::Twist)override;
  void SetImuData(sensor_msgs::msg::Imu)override;
  void SetJointStateData(sensor_msgs::msg::JointState,const std::unordered_map<std::string,int>&)override;
  void SetTransitionStartCommand(const my_ros2_proto::msg::JointCommand&,int32_t)override;
  void SetLoggingActive(bool)override;
  void StopLoggingWorker()override;
  void Update()override;
  my_ros2_proto::msg::JointCommand GetJointCmdData()override;
 private:
  using Clock=std::chrono::steady_clock;
  struct Sample {
    int64_t stamp=0;uint64_t session=0,tick=0;int fault=0;
    double phase=0,rate=0,cmd=0,margin_l=0,margin_r=0;
    beyond_mimic::Vec4d imu{1,0,0,0};beyond_mimic::Vec3d gyro{},accel{},pelvis_w{};
    beyond_mimic::Joints q{},dq{},target{},action{},effort{};
  };
  struct LevelSample {Clock::time_point time; beyond_mimic::Vec3d up{};};
  void WriterLoop();
  void CaptureDiag(const my_ros2_proto::msg::JointCommand&);
  void InitializeLevel();
  void Fail(int,const char*);
  beyond_mimic::Config config_;
  beyond_mimic::Joints support0_target_{};
  double entry_pose_tolerance_rad_=.25;
  std::unique_ptr<beyond_mimic::CyclicGait>gait_;
  std::unique_ptr<beyond_mimic::PolicyCore>core_;
  std::unique_ptr<beyond_mimic::OnnxPolicy>policy_;
  std::unique_ptr<dcu_driver_module::AnkleMarginMonitor>ankle_audit_;
  std::array<bool,29>parallel_{};
  std::array<size_t,3>lumbar_{};
  std::array<size_t,4>ankles_{};
  beyond_mimic::Snapshot snapshot_;
  sensor_msgs::msg::Imu raw_imu_;
  Clock::time_point imu_time_{},joint_time_{},cmd_time_{};
  bool joint_ready_=false,imu_ready_=false;
  std::mutex level_mutex_;
  std::array<LevelSample,200>level_samples_{};size_t level_count_=0,level_head_=0;
  beyond_mimic::Vec4d level_q_{1,0,0,0};
  beyond_mimic::Vec3d gyro_bias_{};
  bool auto_level_=true,compensate_gyro_=true;
  bool imu_is_anchor_=false;
  double max_level_tilt_=.35,max_level_gyro_=.15,max_tilt_=.85;
  double timeout_s_=.1,cmd_timeout_s_=.5,deadzone_=.05,handover_s_=.2;
  double pitch_min_=-.16,pitch_max_=.65,roll_min_=-.28,roll_max_=.28;
  size_t lumbar_limit_=10,lumbar_hits_=0,support_=0;
  uint64_t tick_=0,handover_ticks_=0;bool first_=true,has_handover_=false;
  int fault_=0;
  my_ros2_proto::msg::JointCommand handover_;
  double requested_vx_=0;
  bool diag_enabled_=true,diag_staged_=false;
  std::string diag_dir_;Sample staging_{};
  static constexpr size_t kRing=256;
  std::array<Sample,kRing>ring_{};
  std::atomic<size_t>write_{0},read_{0};std::atomic<uint64_t>dropped_{0},session_{0};
  std::atomic<bool>worker_running_{false};std::thread worker_;
};
}
