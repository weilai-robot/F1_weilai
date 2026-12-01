#include "control_module/rl_controller.h"
#include <string.h>
#include <iostream>
#include <cmath>
#include <algorithm>
#include <unordered_map>

namespace xyber_x1_infer::rl_control_module {

RLController::RLController(const bool use_sim_handles)
    : ControllerBase(use_sim_handles),
      memory_info_(Ort::MemoryInfo::CreateCpu(OrtArenaAllocator, OrtMemTypeDefault)) {
}

void RLController::Init(const YAML::Node& cfg_node) {
  // 初始化 joint_names_
  joint_names_.clear();
  joint_names_ = cfg_node["joint_list"].as<std::vector<std::string>>();
  // printf("joint_names_: ");
  // for (const auto &name : joint_names_) {
  //   printf("%s ", name.c_str());
  // }
  // printf("\n");
  joint_state_data_.name = joint_names_;
  joint_state_data_.position.resize(joint_names_.size(), 0.0);
  joint_state_data_.velocity.resize(joint_names_.size(), 0.0);
  joint_state_data_.effort.resize(joint_names_.size(), 0.0);

  // 初始化 joint_conf_
  joint_conf_.init_state = Eigen::Map<vector_t>(cfg_node["init_state"].as<std::vector<double>>().data(), cfg_node["init_state"].as<std::vector<double>>().size());
  joint_conf_.stiffness = Eigen::Map<vector_t>(cfg_node["stiffness"].as<std::vector<double>>().data(), cfg_node["stiffness"].as<std::vector<double>>().size());
  joint_conf_.damping = Eigen::Map<vector_t>(cfg_node["damping"].as<std::vector<double>>().data(), cfg_node["damping"].as<std::vector<double>>().size());
  // std::cout << "init_state: " << joint_conf_.init_state.transpose() << std::endl;
  // std::cout << "stiffness: " << joint_conf_.stiffness.transpose() << std::endl;
  // std::cout << "damping: " << joint_conf_.damping.transpose() << std::endl;

  // 其他 RL 参数
  // clang-format off
  walk_step_conf_.action_scale  = cfg_node["walk_step_conf"]["action_scale"].as<double>();
  walk_step_conf_.decimation    = cfg_node["walk_step_conf"]["decimation"].as<int32_t>();
  walk_step_conf_.cycle_time    = cfg_node["walk_step_conf"]["cycle_time"].as<double>();
  walk_step_conf_.sw_mode       = cfg_node["walk_step_conf"]["sw_mode"].as<bool>();
  walk_step_conf_.cmd_threshold = cfg_node["walk_step_conf"]["cmd_threshold"].as<double>();
  // r31 显式开关：缺省 false，旧策略(如 rl_walk_leg_shoulder)保持原相位/历史逻辑
  r31_mode_ = cfg_node["walk_step_conf"]["r31_mode"]
                  ? cfg_node["walk_step_conf"]["r31_mode"].as<bool>()
                  : false;
  obs_scales_.lin_vel           = cfg_node["obs_scales"]["lin_vel"].as<double>();
  obs_scales_.ang_vel           = cfg_node["obs_scales"]["ang_vel"].as<double>();
  obs_scales_.dof_pos           = cfg_node["obs_scales"]["dof_pos"].as<double>();
  obs_scales_.dof_vel           = cfg_node["obs_scales"]["dof_vel"].as<double>();
  obs_scales_.quat              = cfg_node["obs_scales"]["quat"].as<double>();
  onnx_conf_.policy_file        = cfg_node["onnx_conf"]["policy_file"].as<std::string>();
  onnx_conf_.actions_size       = cfg_node["onnx_conf"]["actions_size"].as<int32_t>();
  onnx_conf_.observations_size  = cfg_node["onnx_conf"]["observations_size"].as<int32_t>();
  onnx_conf_.num_hist           = cfg_node["onnx_conf"]["num_hist"].as<int32_t>();
  onnx_conf_.observations_clip  = cfg_node["onnx_conf"]["observations_clip"].as<double>();
  onnx_conf_.actions_clip       = cfg_node["onnx_conf"]["actions_clip"].as<double>();
  // 线程数带默认值 1：兼容旧配置，且默认即单线程串行（避免 ORT 默认吃满全部核）
  onnx_conf_.inter_op_threads = cfg_node["onnx_conf"]["inter_op_threads"]
                                    ? cfg_node["onnx_conf"]["inter_op_threads"].as<int32_t>()
                                    : 1;
  onnx_conf_.intra_op_threads = cfg_node["onnx_conf"]["intra_op_threads"]
                                    ? cfg_node["onnx_conf"]["intra_op_threads"].as<int32_t>()
                                    : 1;
  lpf_conf_.wc                  = cfg_node["lpf_conf"]["wc"].as<double>();
  lpf_conf_.ts                  = cfg_node["lpf_conf"]["ts"].as<double>();
  lpf_conf_.enabled             = cfg_node["lpf_conf"]["enabled"]
                                      ? cfg_node["lpf_conf"]["enabled"].as<bool>()
                                      : true;  // r31: 旧配置无该字段时保持开机行为
  auto paralle_list = cfg_node["lpf_conf"]["paralle_list"].as<std::vector<std::string>>();
  lpf_conf_.paralle_list        = std::set<std::string>(paralle_list.begin(), paralle_list.end());
  // r31 交接过渡：缺省/0 关闭；>0 时按该时长线性过渡
  transition_conf_.duration_s   = (cfg_node["transition_conf"] && cfg_node["transition_conf"]["duration_s"])
                                      ? cfg_node["transition_conf"]["duration_s"].as<double>()
                                      : 0.0;
  LoadModel();
  // clang-format on
  actions_.resize(onnx_conf_.actions_size);
  observations_.resize(onnx_conf_.observations_size * onnx_conf_.num_hist);
  last_actions_.resize(onnx_conf_.actions_size);
  last_actions_.setZero();
  propri_history_buffer_.resize(onnx_conf_.observations_size * onnx_conf_.num_hist);
  loop_count_ = 0;
  low_pass_filters_.clear();
  for (size_t i = 0; i < onnx_conf_.actions_size; ++i) {
    low_pass_filters_.emplace_back(lpf_conf_.wc, lpf_conf_.ts);
  }
  propri_.joint_pos.resize(onnx_conf_.actions_size);
  propri_.joint_vel.resize(onnx_conf_.actions_size);
}

void RLController::RestartController() {
  is_first_frame_ = true;
  phase_time_ = 0.0;
  force_infer_ = true;  // 重入首周期先做观测初始化+推理，再用新动作生成命令
  // 交接过渡由随后的 SetTransitionStartCommand 重新开启；此处先清零
  transition_active_ = false;
  transition_cycle_ = 0;
}

void RLController::SetTransitionStartCommand(
    const my_ros2_proto::msg::JointCommand &prev_cmd, int32_t freq) {
  if (transition_conf_.duration_s <= 0.0 || freq <= 0) {
    transition_active_ = false;
    return;
  }
  // 按关节名索引上一拍实际下发命令
  std::unordered_map<std::string, int> idx;
  for (int i = 0; i < static_cast<int>(prev_cmd.name.size()); ++i) {
    idx[prev_cmd.name[i]] = i;
  }
  const size_t n = joint_names_.size();
  trans_pos_.assign(n, 0.0);
  trans_kp_.assign(n, 0.0);
  trans_kd_.assign(n, 0.0);
  trans_eff_.assign(n, 0.0);
  for (size_t j = 0; j < n; ++j) {
    auto it = idx.find(joint_names_[j]);
    if (it == idx.end()) continue;
    const int k = it->second;
    // prev_cmd 为控制器坐标（joint_offset 已在 ControlModule 侧还原），
    // 直接作为过渡起点；发布时由 ControlModule 统一加一次偏置。
    trans_pos_[j] = prev_cmd.position[k];
    trans_kp_[j] = prev_cmd.stiffness[k];
    trans_kd_[j] = prev_cmd.damping[k];
    trans_eff_[j] = prev_cmd.effort[k];
  }
  transition_total_cycles_ =
      std::max(1, static_cast<int>(std::lround(transition_conf_.duration_s * static_cast<double>(freq))));
  transition_cycle_ = 0;
  transition_active_ = true;
}

void RLController::Update() {
  UpdateStateEstimation();
  // compute observation & actions
  // 重入首周期作为新节拍起点(第 0 拍强制推理)；之后在 decimation 整数倍推理(0,20,40...)
  bool do_infer = false;
  if (force_infer_) {
    force_infer_ = false;
    loop_count_ = 0;
    do_infer = true;
  }
  if (do_infer || loop_count_ % walk_step_conf_.decimation == 0) {
    ComputeObservation();
    ComputeActions();
  }
  loop_count_++;
}

my_ros2_proto::msg::JointCommand RLController::GetJointCmdData() {
  my_ros2_proto::msg::JointCommand joint_cmd;
  joint_cmd.name = joint_names_;
  joint_cmd.position.resize(joint_names_.size());
  joint_cmd.velocity.resize(joint_names_.size());
  joint_cmd.effort.resize(joint_names_.size());
  joint_cmd.damping.resize(joint_names_.size());
  joint_cmd.stiffness.resize(joint_names_.size());

  // 交接过渡进度：s∈[0,1)，1 表示过渡完成（直接用 r31 输出）
  const bool trans = transition_active_;
  const double s = (trans && transition_total_cycles_ > 0)
                       ? std::min(1.0, static_cast<double>(transition_cycle_) /
                                           static_cast<double>(transition_total_cycles_))
                       : 1.0;
  auto lerp = [](double a, double b, double t) { return a + (b - a) * t; };

  // get action
  for (int ii = 0; ii < onnx_conf_.actions_size; ii++) {
    scalar_t pos_des = actions_[ii] * walk_step_conf_.action_scale + joint_conf_.init_state(ii);
    double stiffness = joint_conf_.stiffness(ii);
    double damping = joint_conf_.damping(ii);

    const bool is_parallel =
        lpf_conf_.paralle_list.find(joint_names_[ii]) != lpf_conf_.paralle_list.end();

    // 先算出 r31 自身的目标命令
    double out_pos = 0.0, out_eff = 0.0, out_kp = 0.0, out_kd = 0.0;
    if (!is_parallel) {
      // 串联：位置 + 增益
      double pos_des_out = pos_des;
      if (lpf_conf_.enabled) {
        low_pass_filters_[ii].input(pos_des);
        pos_des_out = low_pass_filters_[ii].output();
      }
      out_pos = pos_des_out;
      out_eff = 0.0;
      out_kp = stiffness;
      out_kd = damping;
    } else {
      // 并联踝：由本控制器 PD 算出目标力矩；位置/增益置 0（纯力矩通道）
      double tau_des = stiffness * (pos_des - propri_.joint_pos[ii]) + damping * (0.0 - propri_.joint_vel[ii]);
      double tau_des_out = tau_des;
      if (lpf_conf_.enabled) {
        low_pass_filters_[ii].input(tau_des);
        tau_des_out = low_pass_filters_[ii].output();
      }
      out_pos = 0.0;
      out_eff = tau_des_out;
      out_kp = 0.0;
      out_kd = 0.0;
    }

    // 交接过渡：从切换前最后一拍实际下发命令平滑切到 r31 输出
    if (trans && s < 1.0) {
      if (!is_parallel) {
        // 串联髋/膝：位置、Kp、Kd 一起从上一拍线性过渡到 r31
        out_pos = lerp(trans_pos_[ii], out_pos, s);
        out_kp = lerp(trans_kp_[ii], out_kp, s);
        out_kd = lerp(trans_kd_[ii], out_kd, s);
        out_eff = 0.0;
      } else {
        // 并联踝：增益衰减期保持上一拍站立位置目标（驱动对 position 做逆解，
        // 有增益时把 position 插向力矩占位 0 会额外改变电机位置目标），
        // Kp/Kd 线性降到 0，同时引入 r31 力矩；增益归零后才切到纯力矩(pos=0)。
        const double kp = lerp(trans_kp_[ii], 0.0, s);
        const double kd = lerp(trans_kd_[ii], 0.0, s);
        out_pos = (kp > 0.0) ? trans_pos_[ii] : 0.0;
        out_eff = lerp(trans_eff_[ii], out_eff, s);
        out_kp = kp;
        out_kd = kd;
      }
    }

    joint_cmd.position[ii] = out_pos;
    joint_cmd.velocity[ii] = 0.0;
    joint_cmd.effort[ii] = out_eff;
    joint_cmd.stiffness[ii] = out_kp;
    joint_cmd.damping[ii] = out_kd;
    last_actions_(ii, 0) = actions_[ii];
  }

  // 推进过渡计数；到达总周期后关闭，此后即为纯 r31 输出
  if (transition_active_) {
    if (++transition_cycle_ >= transition_total_cycles_) {
      transition_active_ = false;
    }
  }
  return joint_cmd;
}

void RLController::LoadModel() {
  // create env
  std::shared_ptr<Ort::Env> onnxEnvPrt(new Ort::Env(ORT_LOGGING_LEVEL_WARNING, "LeggedOnnxController"));
  Ort::SessionOptions sessionOptions;
  sessionOptions.SetInterOpNumThreads(onnx_conf_.inter_op_threads);
  sessionOptions.SetIntraOpNumThreads(onnx_conf_.intra_op_threads);
  // 禁用算子内空闲 worker 自旋，避免在管家核上持续 busy-wait 产生背景噪声
  sessionOptions.AddConfigEntry("session.intra_op.allow_spinning", "0");
  session_ptr_ = std::make_unique<Ort::Session>(*onnxEnvPrt, onnx_conf_.policy_file.c_str(), sessionOptions);

  // get input and output info
  input_names_.clear();
  output_names_.clear();
  input_shapes_.clear();
  output_shapes_.clear();

  Ort::AllocatorWithDefaultOptions allocator;
  for (size_t ii = 0; ii < session_ptr_->GetInputCount(); ++ii) {
    char* tempstring = new char[strlen(session_ptr_->GetInputNameAllocated(ii, allocator).get()) + 1];
    strcpy(tempstring, session_ptr_->GetInputNameAllocated(ii, allocator).get());
    input_names_.push_back(tempstring);
    input_shapes_.push_back(session_ptr_->GetInputTypeInfo(ii).GetTensorTypeAndShapeInfo().GetShape());
  }

  for (size_t ii = 0; ii < session_ptr_->GetOutputCount(); ++ii) {
    char* tempstring = new char[strlen(session_ptr_->GetOutputNameAllocated(ii, allocator).get()) + 1];
    strcpy(tempstring, session_ptr_->GetOutputNameAllocated(ii, allocator).get());
    output_names_.push_back(tempstring);
    output_shapes_.push_back(session_ptr_->GetOutputTypeInfo(ii).GetTensorTypeAndShapeInfo().GetShape());
  }
}

void RLController::UpdateStateEstimation() {
  {
    std::shared_lock<std::shared_mutex> lock(joint_state_mutex_);
    for (size_t ii = 0; ii < onnx_conf_.actions_size; ++ii) {
      std::string joint_name = joint_names_[ii];
      propri_.joint_pos(ii) = joint_state_data_.position[ii];
      propri_.joint_vel(ii) = joint_state_data_.velocity[ii];
    }
  }

  {
    std::shared_lock<std::shared_mutex> lock(imu_mutex_);
    propri_.base_ang_vel(0) = imu_data_.angular_velocity.x;
    propri_.base_ang_vel(1) = imu_data_.angular_velocity.y;
    propri_.base_ang_vel(2) = imu_data_.angular_velocity.z;

    vector3_t gravity_vector(0, 0, -1);
    quaternion_t quat;
    quat.x() = imu_data_.orientation.x;
    quat.y() = imu_data_.orientation.y;
    quat.z() = imu_data_.orientation.z;
    quat.w() = imu_data_.orientation.w;
    matrix_t inverse_rot = GetRotationMatrixFromZyxEulerAngles(QuatToZyx(quat)).inverse();
    propri_.projected_gravity = inverse_rot * gravity_vector;
    propri_.base_euler_xyz = QuatToXyz(quat);
  }
}

void RLController::ComputeObservation() {
  // actions
  vector_t propri_obs(onnx_conf_.observations_size);
  {
    std::shared_lock<std::shared_mutex> lock(joy_mutex_);
    double phase;
    double cmd_norm = std::sqrt(Square(joy_data_.linear.x) + Square(joy_data_.linear.y) + Square(joy_data_.angular.z));
    if (r31_mode_) {
      // r31: 相位按策略步累计(每步 decimation*0.001 秒)，站立时清零；与训练 0.7s 周期一致
      if (walk_step_conf_.sw_mode && cmd_norm <= walk_step_conf_.cmd_threshold) {
        phase_time_ = 0.0;
      } else {
        phase_time_ += 0.001 * walk_step_conf_.decimation;
      }
      phase = phase_time_ / walk_step_conf_.cycle_time;
    } else {
      // 旧策略：沿用墙钟相位
      phase = duration<double>(high_resolution_clock::now().time_since_epoch()).count();
      if (walk_step_conf_.sw_mode && cmd_norm <= walk_step_conf_.cmd_threshold) {
        phase = 0;
      }
      phase = phase / walk_step_conf_.cycle_time;
    }

    // clang-format off
    propri_obs << sin(2 * M_PI * phase),  // 1
                  cos(2 * M_PI * phase),  // 1
                  joy_data_.linear.x * obs_scales_.lin_vel, // 1
                  joy_data_.linear.y * obs_scales_.lin_vel, // 1
                  joy_data_.angular.z, // 1
                  (propri_.joint_pos - joint_conf_.init_state) * obs_scales_.dof_pos, // action_size
                  propri_.joint_vel * obs_scales_.dof_vel, // action_size
                  last_actions_, // action_size
                  propri_.base_ang_vel * obs_scales_.ang_vel, // 3
                  propri_.base_euler_xyz * obs_scales_.quat; // 3
    // clang-format on
  }

  if (is_first_frame_) {
    for (size_t ii = 0; ii < joint_names_.size(); ++ii) {
      if (lpf_conf_.paralle_list.find(joint_names_[ii]) == lpf_conf_.paralle_list.end()) {
        // serial
        low_pass_filters_[ii].init(propri_.joint_pos[ii]);
      } else {
        // parallel
        low_pass_filters_[ii].init(0);
      }
    }

    if (r31_mode_) {
      // r31: 清零上一动作与历史，下面只追加一帧新观测(与训练 reset 一致)
      last_actions_.setZero();
      for (int ii = 5 + onnx_conf_.actions_size * 2; ii < 5 + onnx_conf_.actions_size * 3; ++ii) {
        propri_obs(ii, 0) = 0.0;
      }
      propri_history_buffer_.setZero();
    } else {
      // 旧策略：当前观测的上一动作段清零后，用它填满整个历史缓冲
      for (int ii = 5 + onnx_conf_.actions_size * 2; ii < 5 + onnx_conf_.actions_size * 3; ++ii) {
        propri_obs(ii, 0) = 0.0;
      }
      for (int ii = 0; ii < onnx_conf_.num_hist; ++ii) {
        propri_history_buffer_.segment(ii * onnx_conf_.observations_size, onnx_conf_.observations_size) = propri_obs.cast<float>();
      }
    }
    is_first_frame_ = false;
  }

  propri_history_buffer_.head(propri_history_buffer_.size() - onnx_conf_.observations_size) = propri_history_buffer_.tail(propri_history_buffer_.size() - onnx_conf_.observations_size);
  propri_history_buffer_.tail(onnx_conf_.observations_size) = propri_obs.cast<float>();

  for (int ii = 0; ii < (onnx_conf_.observations_size * onnx_conf_.num_hist); ++ii) {
    observations_[ii] = static_cast<float>(propri_history_buffer_[ii]);
  }
  // limit observations range
  scalar_t obs_min = -onnx_conf_.observations_clip;
  scalar_t obs_max = onnx_conf_.observations_clip;
  std::transform(observations_.begin(), observations_.end(), observations_.begin(),
                 [obs_min, obs_max](scalar_t x) { 
                   return std::max(obs_min, std::min(obs_max, x));
                 });
}

void RLController::ComputeActions() {
  // create input tensor object
  std::vector<Ort::Value> input_tensor;
  input_tensor.push_back(Ort::Value::CreateTensor<float>(memory_info_, observations_.data(), observations_.size(), input_shapes_[0].data(),input_shapes_[0].size()));

  std::vector<Ort::Value> output_values = session_ptr_->Run(Ort::RunOptions{}, input_names_.data(), input_tensor.data(), 1, output_names_.data(), 1);

  for (int i = 0; i < onnx_conf_.actions_size; ++i) {
    actions_[i] = *(output_values[0].GetTensorMutableData<float>() + i);
  }
  // limit action range
  scalar_t action_min = -onnx_conf_.actions_clip;
  scalar_t action_max = onnx_conf_.actions_clip;
  std::transform(actions_.begin(), actions_.end(), actions_.begin(),
                 [action_min, action_max](scalar_t x) {
                   return std::max(action_min, std::min(action_max, x));
                 });
}

} // namespace xyber_x1_infer::