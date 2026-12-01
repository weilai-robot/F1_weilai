#pragma once
#include <onnxruntime/onnxruntime_cxx_api.h>
#include <memory>
#include <set>
#include <atomic>

#include "control_module/controller_base.h"
#include "control_module/rotation_tools.h"

namespace xyber_x1_infer::rl_control_module {

class RLController : public ControllerBase {
 public:
  RLController(const bool use_sim_handles);
  ~RLController() = default;

  void Init(const YAML::Node &cfg_node) override;
  void RestartController() override;

  void Update() override;
  my_ros2_proto::msg::JointCommand GetJointCmdData() override;
  void SetTransitionStartCommand(const my_ros2_proto::msg::JointCommand &prev_cmd, int32_t freq) override;

 private:
  void LoadModel();
  void UpdateStateEstimation();
  void ComputeObservation();
  void ComputeActions();

 private:
  struct WalkStepConf {
    double action_scale;
    int decimation;
    double cycle_time;
    bool sw_mode;
    double cmd_threshold;
  } walk_step_conf_;

  struct ObsScales {
    double lin_vel;
    double ang_vel;
    double dof_pos;
    double dof_vel;
    double quat;
  } obs_scales_;

  struct OnnxConf {
    std::string policy_file;
    int actions_size;
    int observations_size;
    int num_hist;
    double observations_clip;
    double actions_clip;
    int inter_op_threads;   // 算子间并行线程数（顺序 MLP 用 1）
    int intra_op_threads;   // 算子内并行线程数（实时控制用 1，避免 fork worker 到隔离核外）
  } onnx_conf_;

  struct LPFConf {
    double wc;
    double ts;
    bool enabled = true;  // r31: 配置缺省时保持旧行为(开启)；显式 false 则直通
    std::set<std::string> paralle_list;
  } lpf_conf_;

  // 交接过渡（站立→行走）：把切换前最后一拍实际下发命令平滑过渡到 r31 输出
  struct TransitionConf {
    double duration_s = 0.0;  // 0/缺省 = 关闭(旧行为)
  } transition_conf_;
  bool transition_active_{false};
  int transition_total_cycles_{0};
  int transition_cycle_{0};
  std::vector<double> trans_pos_;  // 切换前下发值（按 joint_names_ 索引）
  std::vector<double> trans_kp_;
  std::vector<double> trans_kd_;
  std::vector<double> trans_eff_;

  // onnx
  std::unique_ptr<Ort::Session> session_ptr_;
  Ort::MemoryInfo memory_info_;
  std::vector<const char *> input_names_;
  std::vector<const char *> output_names_;
  std::vector<std::vector<int64_t>> input_shapes_;
  std::vector<std::vector<int64_t>> output_shapes_;

  // compute in algorithm
  std::vector<float> actions_;
  std::vector<float> observations_;
  vector_t last_actions_;
  // vector_t propri_history_buffer_;
  Eigen::Matrix<float, Eigen::Dynamic, 1> propri_history_buffer_;
  struct Proprioception {
    vector_t joint_pos;
    vector_t joint_vel;
    vector3_t base_ang_vel;
    vector3_t base_euler_xyz;
    vector3_t projected_gravity;
  } propri_;

  // other
  int64_t loop_count_;
  double phase_time_{0.0};  // r31: 相位按策略步累计(20ms/步)，站立时清零
  bool r31_mode_{false};    // 仅 r31 配置启用：步进相位 + 进入/重入清零历史单帧
  bool force_infer_{false}; // 重入后首个周期强制先做观测初始化+推理
  std::vector<digital_lp_filter<double>> low_pass_filters_;
  std::atomic_bool is_first_frame_{true};
};

}  // namespace xyber_x1_infer::rl_control_module
