#include "control_module/control_module.h"

#include <pthread.h>
#include <cmath>
#include <stdexcept>
#include <algorithm>

#include "aimrt_module_ros2_interface/channel/ros2_channel.h"
#include "control_module/global.h"
#include "dcu_driver_module/dcu_driver_module.h"
#include "internal/common_utils.h"
#include <std_msgs/msg/float32.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/string.hpp>

namespace xyber_x1_infer::rl_control_module {

using dcu_driver_module::DcuDriverModule;

bool ControlModule::Initialize(aimrt::CoreRef core) {
  // Save aimrt framework handle
  core_ = core;
  SetLogger(core_.GetLogger());
  subs_.clear();

  auto file_path = core_.GetConfigurator().GetConfigFilePath();
  try {
    if (!file_path.empty()) {
      YAML::Node cfg_node = YAML::LoadFile(file_path.data());
      freq_ = cfg_node["control_frequecy"].as<int32_t>();
      use_sim_handles_ = cfg_node["use_sim_handles"].as<bool>();
      rt_priority_ = cfg_node["rt_priority"] ? cfg_node["rt_priority"].as<int32_t>() : -1;
      bind_cpu_ = cfg_node["bind_cpu"] ? cfg_node["bind_cpu"].as<int32_t>() : -1;

      // 解析状态机
      last_trigger_time_ = high_resolution_clock::now();
      state_machine_.Init(cfg_node["robot_states"]);
      for (auto iter = cfg_node["robot_states"].begin(); iter != cfg_node["robot_states"].end(); iter++) {
        auto trigger_topic = iter->second["trigger_topic"].as<std::string>();
        if (trigger_topics_.find(trigger_topic) != trigger_topics_.end()) {
          continue;
        }
        trigger_topics_.insert(trigger_topic);
        subs_.push_back(core_.GetChannelHandle().GetSubscriber(trigger_topic));
        bool ret = aimrt::channel::Subscribe<std_msgs::msg::Float32>(subs_.back(),
          [this, trigger_topic](const std::shared_ptr<const std_msgs::msg::Float32>& msg) {
            // 多个触发订阅共享 last_trigger_time_：节流判断与入队都在 pending_mutex_ 内原子完成
            std::lock_guard<std::mutex> lock(pending_mutex_);
            const bool stop = trigger_topic == "/stand_mode" || trigger_topic == "/idle_mode" ||
                              trigger_topic == "/keep_mode";
            const bool walk = trigger_topic == "/walk_mode";
            // 停止请求优先于尚未执行的行走请求，不受行走触发节流影响。
            if (stop || (pending_events_.empty() &&
                         (walk || Throttler(high_resolution_clock::now(), last_trigger_time_, milliseconds(1000))))) {
              if (stop) pending_events_.clear();
              pending_events_.push_back(trigger_topic);
              pending_switch_ = true;
            }
          });
        AIMRT_CHECK_ERROR_THROW(ret, "Subscribe failed.");
      }
      // auto controller_names = state_machine_.GetCurrentControllerNames();
      // for (auto name : controller_names) {
      //   printf("name: %s\n", name.c_str());
      // }

      // 解析控制器
      for (auto iter = cfg_node["controllers"].begin(); iter != cfg_node["controllers"].end(); iter++) {
        std::string controller_name = iter->first.as<std::string>();
        // printf("controller: %s\n", controller_name.c_str());

        if (controller_name.substr(0, 3) == "rl_") {
          controller_map_[controller_name] = std::make_shared<RLController>(use_sim_handles_, freq_);
        } else if (controller_name.substr(0, 3) == "pd_") {
          controller_map_[controller_name] = std::make_shared<PDController>(use_sim_handles_);
        } else {
          AIMRT_ERROR("Unknown controller type: {}", controller_name);
        }
        controller_map_[controller_name]->Init(iter->second);
      }

      // 设置 joint_xxx_index_map_ 的尺度
      for (const auto& joint : cfg_node["joint_list"]) {
        joint_state_index_map_[joint.as<std::string>()] = -1;
      }
      std::vector<std::string> joint_list = cfg_node["joint_list"].as<std::vector<std::string>>();
      for (size_t ii = 0; ii < joint_list.size(); ++ii) {
        joint_cmd_index_map_[joint_list[ii]] = ii;
      }
      joint_offset_map_ = cfg_node["joint_offset"].as<std::map<std::string, double>>();
      // printf("joint_cmd_index_map_: ");
      // for (const auto& pair : joint_cmd_index_map_) {
      //   printf("%s: %d, ", pair.first.c_str(), pair.second);
      // }
      // printf("\n");

      // 控制器订阅
      subs_.push_back(core_.GetChannelHandle().GetSubscriber(cfg_node["sub_joy_vel_name"].as<std::string>()));
      bool ret = aimrt::channel::Subscribe<geometry_msgs::msg::Twist>(subs_.back(), 
        [this](const std::shared_ptr<const geometry_msgs::msg::Twist>& msg) {
          auto controller_names = state_machine_.GetCurrentControllerNames();
          for (const auto& name : controller_names) {
            controller_map_[name]->SetCmdData(*msg);
          }
        });

      subs_.push_back(core_.GetChannelHandle().GetSubscriber("/walk_joystick_source"));
      ret &= aimrt::channel::Subscribe<std_msgs::msg::String>(
          subs_.back(), [this](const std::shared_ptr<const std_msgs::msg::String>& msg) {
            JoystickCmdSource source = JoystickCmdSource::kUnknown;
            if (msg->data == "constant") source = JoystickCmdSource::kConstant;
            if (msg->data == "gear") source = JoystickCmdSource::kGear;
            joystick_cmd_source_.store(source);
          });

      subs_.push_back(core_.GetChannelHandle().GetSubscriber(cfg_node["sub_imu_data_name"].as<std::string>()));
      ret &= aimrt::channel::Subscribe<sensor_msgs::msg::Imu>(subs_.back(),
        [this](const std::shared_ptr<const sensor_msgs::msg::Imu>& msg) {
          // 与 /joint_states 保持一致，广播给所有控制器，避免切入 walk_leg 首帧读到全零/历史脏 IMU
          for (const auto& controller : controller_map_) {
            controller.second->SetImuData(*msg);
          }
        });

      subs_.push_back(core_.GetChannelHandle().GetSubscriber(cfg_node["sub_joint_state_name"].as<std::string>()));
      ret &= aimrt::channel::Subscribe<sensor_msgs::msg::JointState>(subs_.back(), 
        [this](const std::shared_ptr<const sensor_msgs::msg::JointState>& msg) {
          // 仅初始化一次 joint_state_index_map_
          if (joint_state_index_map_.begin()->second == -1) {
            for (size_t i = 0; i < msg->name.size(); i++) {
              joint_state_index_map_[msg->name[i]] = i;
            }
          }

          // 新设置的 offset
          sensor_msgs::msg::JointState temp_msg = *msg;
          for (const auto& joint : joint_offset_map_) {
            temp_msg.position[joint_state_index_map_.at(joint.first)] -= joint.second;
          }

          for (const auto& controller : controller_map_) {
            controller.second->SetJointStateData(temp_msg, joint_state_index_map_);
          }
        });

      // 电机层指令/反馈（dcu actuator_debug=true 时发布；walk_diag 记录电机侧扭矩）
      const std::string actuator_cmd_topic =
          cfg_node["sub_actuator_cmd_name"] ? cfg_node["sub_actuator_cmd_name"].as<std::string>() : "/actuator_cmd";
      const std::string actuator_state_topic =
          cfg_node["sub_actuator_state_name"] ? cfg_node["sub_actuator_state_name"].as<std::string>() : "/actuator_states";
      subs_.push_back(core_.GetChannelHandle().GetSubscriber(actuator_cmd_topic));
      ret &= aimrt::channel::Subscribe<my_ros2_proto::msg::JointCommand>(
          subs_.back(),
          [this](const std::shared_ptr<const my_ros2_proto::msg::JointCommand>& msg) {
            for (const auto& controller : controller_map_) {
              controller.second->SetActuatorCmdData(*msg);
            }
          });
      subs_.push_back(core_.GetChannelHandle().GetSubscriber(actuator_state_topic));
      ret &= aimrt::channel::Subscribe<sensor_msgs::msg::JointState>(
          subs_.back(),
          [this](const std::shared_ptr<const sensor_msgs::msg::JointState>& msg) {
            for (const auto& controller : controller_map_) {
              controller.second->SetActuatorStateData(*msg);
            }
          });
      AIMRT_INFO("Subscribed actuator topics: {} , {}", actuator_cmd_topic, actuator_state_topic);
      AIMRT_CHECK_ERROR_THROW(ret, "Subscribe failed.");

      // 控制器发布
      joint_cmd_pub_ = core_.GetChannelHandle().GetPublisher(cfg_node["pub_joint_cmd_name"].as<std::string>());
      walk_active_pub_ = core_.GetChannelHandle().GetPublisher("/walk_leg_active");
      aimrt::channel::RegisterPublishType<std_msgs::msg::Bool>(walk_active_pub_);
      executor_ = core_.GetExecutorManager().GetExecutor("rl_control_pub_thread");
      AIMRT_CHECK_ERROR_THROW(executor_, "Can not get executor 'rl_control_pub_thread'.");
      aimrt::channel::RegisterPublishType<my_ros2_proto::msg::JointCommand>(joint_cmd_pub_);
    }
  } catch (const std::exception& e) {
    AIMRT_ERROR("Init failed, {}", e.what());
    return false;
  }

  AIMRT_INFO("Init succeeded.");
  return true;
}

bool ControlModule::Start() {
  AIMRT_INFO("thread safe [{}]", executor_.ThreadSafe());
  try {
    auto done = main_loop_done_.get_future();
    executor_.Execute([this]() {
      MainLoop();
      main_loop_done_.set_value();
    });
    main_loop_done_future_ = std::move(done);
    AIMRT_INFO("Started succeeded.");
  } catch (const std::exception& e) {
    AIMRT_ERROR("Start failed, {}", e.what());
    return false;
  }
  return true;
}

void ControlModule::Shutdown() {
  run_flag_.store(false);
  if (main_loop_done_future_.valid()) main_loop_done_future_.wait();
}

// walk_diag 触发：按当前状态里激活的 RL 控制器设置日志开关（进入 r31 行走开、退出关）
void ControlModule::UpdateRlLoggingState(const std::string& state_name) {
  const auto active_controller_names = state_machine_.GetCurrentControllerNames();
  const bool logging_allowed =
      DcuDriverModule::GetLoggingStopReason() == DcuDriverModule::LoggingStopReason::kNone;
  int active_rl_count = 0;
  for (auto& [name, controller] : controller_map_) {
    auto rl_controller = std::dynamic_pointer_cast<RLController>(controller);
    if (!rl_controller) {
      continue;
    }
    const bool active =
        std::find(active_controller_names.begin(), active_controller_names.end(), name) !=
        active_controller_names.end();
    rl_controller->SetLoggingActive(logging_allowed && active);
    if (logging_allowed && active) {
      ++active_rl_count;
    }
  }
  AIMRT_INFO("[Diag Trigger] State '{}': {} active RL controller(s)", state_name, active_rl_count);
}

bool ControlModule::MainLoop() {
  bool success = true;
  try {
    AIMRT_INFO("Start MainLoop.");
    // 设置线程实时属性（参数从 yaml 配置读取，与 dcu 模块同模式）
    if (!xyber_utils::SetRealTimeThread(pthread_self(), "rl_control_pub", rt_priority_, bind_cpu_)) {
      AIMRT_ERROR("rl_control_pub real-time setup failed, running without SCHED_FIFO/CPU affinity");
    }
    auto const period = nanoseconds(1'000'000'000 / freq_);
    time_point<high_resolution_clock, nanoseconds> next_iteration_time = high_resolution_clock::now();

    my_ros2_proto::msg::JointCommand cmd_msg;
    cmd_msg.name.resize(joint_cmd_index_map_.size(), "");
    cmd_msg.position.resize(joint_cmd_index_map_.size(), 0.0);
    cmd_msg.velocity.resize(joint_cmd_index_map_.size(), 0.0);
    cmd_msg.effort.resize(joint_cmd_index_map_.size(), 0.0);
    cmd_msg.damping.resize(joint_cmd_index_map_.size(), 0.0);
    cmd_msg.stiffness.resize(joint_cmd_index_map_.size(), 0.0);
    std::vector<RLController*> active_rl_controllers;
    active_rl_controllers.reserve(controller_map_.size());

    const auto stop_logging_on_driver_event = [&]() {
      using Reason = DcuDriverModule::LoggingStopReason;
      const char* reason;
      switch (DcuDriverModule::TakeLoggingStopEvent()) {
        case Reason::kTransmissionFault: reason = "transmission_fault"; break;
        case Reason::kFeedbackTimeout: reason = "motor_feedback_timeout"; break;
        case Reason::kDriverShutdown: reason = "driver_shutdown"; break;
        case Reason::kNone: return;
        default: return;
      }
      for (auto* controller : active_rl_controllers) {
        controller->SetLoggingActive(false, reason);
      }
      if (!active_rl_controllers.empty()) {
        AIMRT_INFO("[Diag Trigger] CSV/BIN session ended: {}", reason);
      }
    };

    while (run_flag_) {
      next_iteration_time += period;
      std::this_thread::sleep_until(next_iteration_time);
      stop_logging_on_driver_event();

      // 若行走中实机 IMU 冻结或异常，强制切回 /stand_mode 防止盲走跌倒
      if (!active_rl_controllers.empty() && !DcuDriverModule::IsImuHealthy()) {
        AIMRT_ERROR("IMU unhealthy/frozen during walk; forcing fallback to /stand_mode.");
        {
          std::lock_guard<std::mutex> lock(pending_mutex_);
          pending_events_.clear();
          pending_events_.push_back("/stand_mode");
          pending_switch_ = true;
        }
      }

      // 控制线程内应用切换请求：同周期完成状态切换 + 控制器复位，随后 Update 走首帧强制推理
      if (pending_switch_.exchange(false)) {
        // 切换前最后一拍实际发布的命令（cmd_msg 此时仍是上一周期写入的值），
        // 供新控制器的交接过渡从该命令平滑过渡，避免站立→行走的指令跳变。
        // 注意：cmd_msg.position 在发布处(line≈209)已加过 joint_offset，
        // 过渡起点必须还原成控制器坐标，否则插值后发布时会被再加一次偏置
        // （腿部偏置当前全为 0，故零点回放未暴露此问题）。
        my_ros2_proto::msg::JointCommand prev_cmd = cmd_msg;
        for (size_t i = 0; i < prev_cmd.name.size(); ++i) {
          auto off_it = joint_offset_map_.find(prev_cmd.name[i]);
          if (off_it != joint_offset_map_.end()) {
            prev_cmd.position[i] -= off_it->second;
          }
        }
        std::vector<std::string> events;
        {
          std::lock_guard<std::mutex> lock(pending_mutex_);
          events.swap(pending_events_);
        }
        for (const auto& ev : events) {
          if ((ev == "/walk_mode" || ev == "/walk_mode2") && !DcuDriverModule::IsImuHealthy()) {
            AIMRT_ERROR("Refused state switch [{}]: IMU unhealthy/frozen.", ev);
            continue;
          }
          if (state_machine_.OnEvent(ev)) {
            const auto state = state_machine_.GetCurrentState();
            // 速度来源统一走 /cmd_vel_limiter（joy_stick_module 的 walk_cmd_source: constant|gear）；
            // 此处不再注入固定速度。行走重入不沿用旧指令由 RLController::RestartController 清零负责。
            auto names = state_machine_.GetCurrentControllerNames();
            for (const auto& n : names) {
              controller_map_[n]->RestartController();
            }
            // 先复位再设置过渡起点：新进入的 RL 控制器从 prev_cmd 平滑过渡到 r31 输出
            for (const auto& n : names) {
              controller_map_[n]->SetTransitionStartCommand(prev_cmd, freq_);
            }
            UpdateRlLoggingState(state);
            active_rl_controllers.clear();
            for (const auto& name : names) {
              if (auto* rl = dynamic_cast<RLController*>(controller_map_[name].get())) {
                active_rl_controllers.push_back(rl);
              }
            }
            std_msgs::msg::Bool walk_active;
            walk_active.data = state == "walk_leg";
            aimrt::channel::Publish<std_msgs::msg::Bool>(walk_active_pub_, walk_active);
            AIMRT_INFO("Trigger event: [{}] -> {}", ev, state);
          }
        }
      }

      auto controller_names = state_machine_.GetCurrentControllerNames();
      for (const auto& name : controller_names) {
        controller_map_[name]->Update();
        my_ros2_proto::msg::JointCommand tmp_cmd = controller_map_[name]->GetJointCmdData();
        // 将 tmp_cmd 中的数据复制到 cmd_msg 中
        for (size_t ii = 0; ii < tmp_cmd.name.size(); ii++) {
          int index = joint_cmd_index_map_[tmp_cmd.name[ii].c_str()];
          cmd_msg.name[index] = tmp_cmd.name[ii];
          cmd_msg.position[index] = tmp_cmd.position[ii] + joint_offset_map_[tmp_cmd.name[ii]];
          cmd_msg.velocity[index] = tmp_cmd.velocity[ii];
          cmd_msg.effort[index] = tmp_cmd.effort[ii];
          cmd_msg.damping[index] = tmp_cmd.damping[ii];
          cmd_msg.stiffness[index] = tmp_cmd.stiffness[ii];
        }
      }
      aimrt::channel::Publish<my_ros2_proto::msg::JointCommand>(joint_cmd_pub_, cmd_msg);
      stop_logging_on_driver_event();
      for (auto* controller : active_rl_controllers) {
        controller->RecordPublishedCommand(cmd_msg, joint_cmd_index_map_, joystick_cmd_source_.load());
      }
    }
    AIMRT_INFO("Exit MainLoop.");
  } catch (const std::exception& e) {
    AIMRT_ERROR("Exit MainLoop with exception, {}", e.what());
    success = false;
  }
  for (const auto& entry : controller_map_) {
    if (auto* rl = dynamic_cast<RLController*>(entry.second.get())) {
      rl->StopLoggingWorker();
    }
  }
  return success;
}

}  // namespace xyber_x1_infer::rl_control_module



