#include "control_module/control_module.h"

#include <algorithm>
#include <pthread.h>

#include "aimrt_module_ros2_interface/channel/ros2_channel.h"
#include "control_module/global.h"
#include "internal/common_utils.h"
#include <std_msgs/msg/float32.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>

namespace xyber_x1_infer::rl_control_module {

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
          [this, trigger_topic](const std::shared_ptr<const std_msgs::msg::Float32>& /*msg*/) {
            std::lock_guard<std::mutex> lock(pending_mutex_);
            if (Throttler(high_resolution_clock::now(), last_trigger_time_, milliseconds(1000))) {
              pending_events_.push_back(trigger_topic);
              pending_switch_.store(true);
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

        if (controller_name == "pd_bm_stand") {
          controller_map_[controller_name] = std::make_shared<BeyondMimicStandController>(use_sim_handles_);
        } else if (controller_name.substr(0, 3) == "rl_") {
          controller_map_[controller_name] = std::make_shared<RLController>(use_sim_handles_);
        } else if (controller_name.substr(0, 3) == "bm_") {
          if (freq_ != 1000) throw std::runtime_error("BeyondMimic requires1000Hz host /50Hz policy");
          controller_map_[controller_name] = std::make_shared<BeyondMimicController>(use_sim_handles_);
        } else if (controller_name.substr(0, 3) == "pd_") {
          controller_map_[controller_name] = std::make_shared<PDController>(use_sim_handles_);
        } else {
          AIMRT_ERROR("Unknown controller type: {}", controller_name);
          return false;
        }
        controller_map_[controller_name]->Init(iter->second);
      }

      // Build the command layout once. Feedback order is local to each received message.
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
            controller_map_.at(name)->SetCmdData(*msg);
          }
        });

      subs_.push_back(core_.GetChannelHandle().GetSubscriber(cfg_node["sub_imu_data_name"].as<std::string>()));
      ret &= aimrt::channel::Subscribe<sensor_msgs::msg::Imu>(subs_.back(), 
        [this](const std::shared_ptr<const sensor_msgs::msg::Imu>& msg) {
          // 广播到所有控制器（与 /joint_states 一致），保证切换到 PartyMimic/RL 的首帧即拥有最新 IMU 数据
          for (const auto& controller : controller_map_) {
            controller.second->SetImuData(*msg);
          }
        });

      subs_.push_back(core_.GetChannelHandle().GetSubscriber(cfg_node["sub_joint_state_name"].as<std::string>()));
      ret &= aimrt::channel::Subscribe<sensor_msgs::msg::JointState>(subs_.back(), 
        [this](const std::shared_ptr<const sensor_msgs::msg::JointState>& msg) {
          const size_t count = msg->name.size();
          if (count != msg->position.size() || count != msg->velocity.size() ||
              (!msg->effort.empty() && count != msg->effort.size())) {
            AIMRT_ERROR("Invalid joint feedback lengths");
            return;
          }
          // Keep the index paired with this message, including during overlapping callbacks.
          std::unordered_map<std::string, int> index_by_name;
          index_by_name.reserve(count);
          for (size_t i = 0; i < count; ++i) {
            if (!index_by_name.emplace(msg->name[i], i).second) {
              AIMRT_ERROR("Duplicate joint name in feedback");
              return;
            }
          }

          for (const auto& [name, index] : joint_cmd_index_map_) {
            if (index_by_name.find(name) == index_by_name.end()) {
              AIMRT_ERROR("Missing joint feedback: {}", name);
              return;
            }
          }

          sensor_msgs::msg::JointState temp_msg = *msg;
          // ROS JointState permits omitting effort. The PD controllers expect a full array.
          if (temp_msg.effort.empty()) temp_msg.effort.resize(count, 0.0);
          for (const auto& joint : joint_offset_map_) {
            auto it = index_by_name.find(joint.first);
            if (it == index_by_name.end()) {
              AIMRT_ERROR("Missing joint feedback: {}", joint.first);
              return;
            }
            temp_msg.position[it->second] -= joint.second;
          }

          for (const auto& controller : controller_map_) {
            controller.second->SetJointStateData(temp_msg, index_by_name);
          }
        });
      AIMRT_CHECK_ERROR_THROW(ret, "Subscribe failed.");

      // 控制器发布
      joint_cmd_pub_ = core_.GetChannelHandle().GetPublisher(cfg_node["pub_joint_cmd_name"].as<std::string>());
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

bool ControlModule::MainLoop() {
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

    while (run_flag_) {
      next_iteration_time += period;
      std::this_thread::sleep_until(next_iteration_time);

      // 控制线程内应用切换请求：同周期完成状态切换 + 控制器复位 + 交接起点注入，避免线程竞争与首帧跳变
      if (pending_switch_.exchange(false)) {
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
          if (state_machine_.OnEvent(ev, [this](const State& target) {
                for (const auto& name : target.controllers_) {
                  std::string reason;
                  if (!controller_map_.at(name)->CanEnter(&reason)) {
                    AIMRT_WARN("Rejected transition to {}: {}", target.state_name_, reason);
                    return false;
                  }
                }
                return true;
              })) {
            const auto now_state = state_machine_.GetCurrentState();
            const auto names = state_machine_.GetCurrentControllerNames();
            for (const auto& name : names) {
              controller_map_.at(name)->RestartController();
            }
            for (const auto& name : names) {
              controller_map_.at(name)->SetTransitionStartCommand(prev_cmd, freq_);
            }
            for (auto& [cname, ctrl] : controller_map_) {
              const bool active =
                  std::find(names.begin(), names.end(), cname) != names.end();
              ctrl->SetLoggingActive(active);
            }
            AIMRT_INFO("Trigger event: [{}] -> {}", ev, now_state);
          }
        }
      }

      auto controller_names = state_machine_.GetCurrentControllerNames();
      for (const auto& name : controller_names) {
        auto& controller = *controller_map_.at(name);
        controller.Update();
        my_ros2_proto::msg::JointCommand tmp_cmd = controller.GetJointCmdData();
        // 将 tmp_cmd 中的数据复制到 cmd_msg 中
        for (size_t ii = 0; ii < tmp_cmd.name.size(); ii++) {
          int index = joint_cmd_index_map_.at(tmp_cmd.name[ii]);
          cmd_msg.name[index] = tmp_cmd.name[ii];
          const auto offset = joint_offset_map_.find(tmp_cmd.name[ii]);
          cmd_msg.position[index] = tmp_cmd.position[ii] +
                                    (offset == joint_offset_map_.end() ? 0.0 : offset->second);
          cmd_msg.velocity[index] = tmp_cmd.velocity[ii];
          cmd_msg.effort[index] = tmp_cmd.effort[ii];
          cmd_msg.damping[index] = tmp_cmd.damping[ii];
          cmd_msg.stiffness[index] = tmp_cmd.stiffness[ii];
        }
      }
      aimrt::channel::Publish<my_ros2_proto::msg::JointCommand>(joint_cmd_pub_, cmd_msg);
    }
    AIMRT_INFO("Exit MainLoop.");
  } catch (const std::exception& e) {
    AIMRT_ERROR("Exit MainLoop with exception, {}", e.what());
    for (auto& entry : controller_map_) {
      entry.second->StopLoggingWorker();
    }
    return false;
  }
  for (auto& entry : controller_map_) {
    entry.second->StopLoggingWorker();
  }
  return true;
}

}  // namespace xyber_x1_infer::rl_control_module



