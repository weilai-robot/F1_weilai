#include "control_module/control_module.h"

#include <algorithm>
#include <cmath>
#include <pthread.h>
#include <stdexcept>
#include <utility>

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
            if (trigger_topic == "/idle_mode") {
              pending_events_ = {trigger_topic};
              pending_switch_.store(true);
              return;
            }
            if (!pending_events_.empty() && pending_events_.front() == "/idle_mode") {
              return;
            }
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
      std::shared_ptr<Super29Controller> super29;
      for (auto iter = cfg_node["controllers"].begin(); iter != cfg_node["controllers"].end(); iter++) {
        std::string controller_name = iter->first.as<std::string>();
        // printf("controller: %s\n", controller_name.c_str());

        if (controller_name.substr(0, 3) == "rl_") {
          controller_map_[controller_name] = std::make_shared<RLController>(use_sim_handles_);
        } else if (controller_name == "super_29") {
          super29 = std::make_shared<Super29Controller>(use_sim_handles_, freq_);
          controller_map_[controller_name] = super29;
        } else if (controller_name.substr(0, 3) == "pd_") {
          controller_map_[controller_name] = std::make_shared<PDController>(use_sim_handles_);
        } else {
          AIMRT_ERROR("Unknown controller type: {}", controller_name);
          return false;
        }
        controller_map_[controller_name]->Init(iter->second);
      }

      std::vector<std::string> joint_list = cfg_node["joint_list"].as<std::vector<std::string>>();
      for (size_t ii = 0; ii < joint_list.size(); ++ii) {
        joint_cmd_index_map_[joint_list[ii]] = ii;
      }
      joint_offset_map_ = cfg_node["joint_offset"].as<std::map<std::string, double>>();
      for (const auto& [name, controller] : controller_map_) {
        for (const auto& joint : controller->GetJointList()) {
          if (!joint_cmd_index_map_.contains(joint) || !joint_offset_map_.contains(joint)) {
            throw std::runtime_error("Controller " + name + " has unknown joint " + joint);
          }
        }
      }
      // printf("joint_cmd_index_map_: ");
      // for (const auto& pair : joint_cmd_index_map_) {
      //   printf("%s: %d, ", pair.first.c_str(), pair.second);
      // }
      // printf("\n");

      // 控制器订阅
      const auto super29_joy_topic = cfg_node["sub_super29_joy_vel_name"];
      if (super29_joy_topic && !super29) {
        throw std::runtime_error("sub_super29_joy_vel_name requires the super_29 controller");
      }
      subs_.push_back(core_.GetChannelHandle().GetSubscriber(cfg_node["sub_joy_vel_name"].as<std::string>()));
      bool ret = aimrt::channel::Subscribe<geometry_msgs::msg::Twist>(subs_.back(), 
        [this, separate_super29_joy = static_cast<bool>(super29_joy_topic)](
            const std::shared_ptr<const geometry_msgs::msg::Twist>& msg) {
          auto controller_names = state_machine_.GetCurrentControllerNames();
          for (const auto& name : controller_names) {
            if (!separate_super29_joy || name != "super_29") {
              controller_map_[name]->SetCmdData(*msg);
            }
          }
        });
      if (super29_joy_topic) {
        subs_.push_back(core_.GetChannelHandle().GetSubscriber(super29_joy_topic.as<std::string>()));
        ret &= aimrt::channel::Subscribe<geometry_msgs::msg::Twist>(subs_.back(),
            [super29](const std::shared_ptr<const geometry_msgs::msg::Twist>& msg) {
              super29->SetCmdData(*msg);
            });
      }

      subs_.push_back(core_.GetChannelHandle().GetSubscriber(cfg_node["sub_imu_data_name"].as<std::string>()));
      ret &= aimrt::channel::Subscribe<sensor_msgs::msg::Imu>(subs_.back(), 
        [this](const std::shared_ptr<const sensor_msgs::msg::Imu>& msg) {
          // 广播到所有控制器，切换模式时可立即读取最新 IMU。
          for (const auto& controller : controller_map_) {
            controller.second->SetImuData(*msg);
          }
        });

      subs_.push_back(core_.GetChannelHandle().GetSubscriber(cfg_node["sub_joint_state_name"].as<std::string>()));
      ret &= aimrt::channel::Subscribe<sensor_msgs::msg::JointState>(subs_.back(), 
        [this](const std::shared_ptr<const sensor_msgs::msg::JointState>& msg) {
          std::lock_guard lock(joint_state_map_mutex_);
          const auto count = msg->name.size();
          if (count == 0 || msg->position.size() != count || msg->velocity.size() != count ||
              msg->effort.size() != count) {
            return;
          }
          if (msg->name != joint_state_names_) {
            std::unordered_map<std::string, int> indices;
            for (size_t i = 0; i < count; ++i) {
              if (!indices.emplace(msg->name[i], i).second) {
                return;
              }
            }
            for (const auto& [joint, _] : joint_cmd_index_map_) {
              if (!indices.contains(joint)) {
                return;
              }
            }
            joint_state_index_map_ = std::move(indices);
            joint_state_names_ = msg->name;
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
      if (super29 && cfg_node["sub_actuator_cmd_name"]) {
        subs_.push_back(core_.GetChannelHandle().GetSubscriber(cfg_node["sub_actuator_cmd_name"].as<std::string>()));
        ret &= aimrt::channel::Subscribe<my_ros2_proto::msg::JointCommand>(subs_.back(),
            [super29](const std::shared_ptr<const my_ros2_proto::msg::JointCommand>& msg) {
              super29->SetActuatorCommand(msg);
            });
      }
      if (super29 && cfg_node["sub_actuator_state_name"]) {
        subs_.push_back(core_.GetChannelHandle().GetSubscriber(cfg_node["sub_actuator_state_name"].as<std::string>()));
        ret &= aimrt::channel::Subscribe<sensor_msgs::msg::JointState>(subs_.back(),
            [super29](const std::shared_ptr<const sensor_msgs::msg::JointState>& msg) {
              super29->SetActuatorState(msg);
            });
      }
      if (cfg_node["rt_walk_trigger_topic"]) {
        if (!super29) {
          throw std::runtime_error("RT walk requires the super_29 controller");
        }
        rt_walk_controller_ = super29;
        // 解析可选的 RT 定时行走参数（前进速度、各阶段时长及结束后是否自动回 stand）。
        Super29RtWalk::Config rt_cfg;
        if (const auto rt_node = cfg_node["rt_walk_conf"]) {
          if (rt_node["wait_seconds"]) rt_cfg.wait_seconds = rt_node["wait_seconds"].as<double>();
          if (rt_node["forward_seconds"]) {
            rt_cfg.forward_seconds = rt_node["forward_seconds"].as<double>();
          }
          if (rt_node["settle_seconds"]) {
            rt_cfg.settle_seconds = rt_node["settle_seconds"].as<double>();
          }
          if (rt_node["forward_speed"]) {
            rt_cfg.forward_speed_mps = rt_node["forward_speed"].as<double>();
          }
          if (rt_node["accel_seconds"]) {
            rt_cfg.accel_seconds = rt_node["accel_seconds"].as<double>();
          }
          if (rt_node["auto_return_stand"]) {
            rt_cfg.auto_return_stand = rt_node["auto_return_stand"].as<bool>();
          }
        }
        if (!(std::isfinite(rt_cfg.wait_seconds) && rt_cfg.wait_seconds >= 0.0 &&
              std::isfinite(rt_cfg.forward_seconds) && rt_cfg.forward_seconds >= 0.0 &&
              std::isfinite(rt_cfg.settle_seconds) && rt_cfg.settle_seconds >= 0.0 &&
              std::isfinite(rt_cfg.forward_speed_mps) &&
              rt_cfg.forward_speed_mps >= Super29RtWalk::kMinForwardSpeedMps &&
              rt_cfg.forward_speed_mps <= Super29RtWalk::kMaxForwardSpeedMps &&
              std::isfinite(rt_cfg.accel_seconds) &&
              rt_cfg.accel_seconds >= Super29RtWalk::kMinAccelSeconds &&
              rt_cfg.accel_seconds <= Super29RtWalk::kMaxAccelSeconds)) {
          throw std::runtime_error(
              "Invalid rt_walk_conf parameters (forward_speed [-0.70, 1.10] m/s, accel_seconds [0.0, 2.0] s)");
        }
        rt_walk_.Configure(rt_cfg);
        rt_walk_controller_->SetAutomaticForwardAccelSeconds(rt_cfg.accel_seconds);
        AIMRT_INFO(
            "super_29 RT walk configured: wait={:.1f}s, forward={:.1f}s @ {:.2f}m/s (accel={:.2f}s), "
            "settle={:.1f}s, auto_return_stand={}",
            rt_cfg.wait_seconds, rt_cfg.forward_seconds, rt_cfg.forward_speed_mps,
            rt_cfg.accel_seconds, rt_cfg.settle_seconds,
            rt_cfg.auto_return_stand ? "true" : "false");
        subs_.push_back(core_.GetChannelHandle().GetSubscriber(cfg_node["rt_walk_trigger_topic"].as<std::string>()));
        ret &= aimrt::channel::Subscribe<std_msgs::msg::Float32>(subs_.back(),
            [this](const std::shared_ptr<const std_msgs::msg::Float32>& msg) {
              const auto now = Super29RtTrigger::Clock::now();
              std::lock_guard lock(pending_mutex_);
              if (rt_trigger_.Observe(msg->data, now)) {
                rt_requested_ = true;
                pending_switch_.store(true);
              }
            });
      }
      if (cfg_node["lt_jog_trigger_topic"]) {
        if (!super29) {
          throw std::runtime_error("LT jog requires the super_29 controller");
        }
        rt_walk_controller_ = super29;
        Super29LtJog::Config lt_cfg;
        if (const auto lt_node = cfg_node["lt_jog_conf"]) {
          if (lt_node["wait_seconds"]) lt_cfg.wait_seconds = lt_node["wait_seconds"].as<double>();
          if (lt_node["jog_seconds"]) lt_cfg.jog_seconds = lt_node["jog_seconds"].as<double>();
          if (lt_node["settle_seconds"]) {
            lt_cfg.settle_seconds = lt_node["settle_seconds"].as<double>();
          }
          if (lt_node["auto_return_stand"]) {
            lt_cfg.auto_return_stand = lt_node["auto_return_stand"].as<bool>();
          }
        }
        if (!(std::isfinite(lt_cfg.wait_seconds) && lt_cfg.wait_seconds >= 0.0 &&
              std::isfinite(lt_cfg.jog_seconds) && lt_cfg.jog_seconds >= 0.0 &&
              std::isfinite(lt_cfg.settle_seconds) && lt_cfg.settle_seconds >= 0.0)) {
          throw std::runtime_error(
              "Invalid lt_jog_conf parameters (wait_seconds/jog_seconds/settle_seconds must be finite and >= 0)");
        }
        lt_jog_.Configure(lt_cfg);
        lt_configured_ = true;
        AIMRT_INFO(
            "super_29 LT jog configured: wait={:.1f}s, jog={:.1f}s, settle={:.1f}s, auto_return_stand={}",
            lt_cfg.wait_seconds, lt_cfg.jog_seconds, lt_cfg.settle_seconds,
            lt_cfg.auto_return_stand ? "true" : "false");
        subs_.push_back(core_.GetChannelHandle().GetSubscriber(cfg_node["lt_jog_trigger_topic"].as<std::string>()));
        ret &= aimrt::channel::Subscribe<std_msgs::msg::Float32>(subs_.back(),
            [this](const std::shared_ptr<const std_msgs::msg::Float32>& msg) {
              const auto now = Super29RtTrigger::Clock::now();
              std::lock_guard lock(pending_mutex_);
              if (lt_trigger_.Observe(msg->data, now)) {
                lt_requested_ = true;
                pending_switch_.store(true);
              }
            });
      }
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
    executor_.Execute([this]() { MainLoop(); });
    AIMRT_INFO("Started succeeded.");
  } catch (const std::exception& e) {
    AIMRT_ERROR("Start failed, {}", e.what());
    return false;
  }
  return true;
}

void ControlModule::Shutdown() { run_flag_.store(false); }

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

    const auto apply_event = [&](const std::string& event) {
      if (!state_machine_.OnEvent(event)) {
        return false;
      }
      auto previous = cmd_msg;
      for (size_t i = 0; i < previous.name.size(); ++i) {
        const auto offset = joint_offset_map_.find(previous.name[i]);
        if (offset != joint_offset_map_.end()) {
          previous.position[i] -= offset->second;
        }
      }
      const auto controllers = state_machine_.GetCurrentControllerNames();
      for (const auto& name : controllers) {
        controller_map_[name]->RestartController();
      }
      for (const auto& name : controllers) {
        controller_map_[name]->SetTransitionStartCommand(previous, freq_);
      }
      AIMRT_INFO("Trigger event: [{}] -> {}", event, state_machine_.GetCurrentState());
      return true;
    };

    while (run_flag_) {
      next_iteration_time += period;
      std::this_thread::sleep_until(next_iteration_time);
      const auto now = Super29RtWalk::Clock::now();

      // 控制线程内应用切换请求：同周期完成状态切换 + 控制器复位 + 交接起点注入，避免线程竞争与首帧跳变
      bool rt_requested = false;
      bool lt_requested = false;
      if (pending_switch_.exchange(false)) {
        std::vector<std::string> events;
        {
          std::lock_guard<std::mutex> lock(pending_mutex_);
          events.swap(pending_events_);
          const bool no_events = events.empty();
          rt_requested = std::exchange(rt_requested_, false) && no_events;
          lt_requested = std::exchange(lt_requested_, false) && no_events;
        }
        for (const auto& ev : events) {
          if (apply_event(ev)) {
            rt_walk_.Cancel();
            lt_jog_.Cancel();
          }
        }
      }

      if (rt_walk_controller_) {
        bool rt_connected = false;
        if (rt_requested || rt_walk_.Active()) {
          std::lock_guard lock(pending_mutex_);
          rt_connected = rt_trigger_.Connected(now);
        }
        if (rt_requested && rt_connected && !lt_jog_.Active() &&
            state_machine_.GetCurrentState() == "stand" && apply_event("/super_29_mode")) {
          rt_walk_.Start(now);
          AIMRT_INFO("super_29: RT walk started");
        }
        const auto rt_action =
            rt_walk_.Update(now, rt_connected, rt_walk_controller_->ReadyForRtWalk());
        if (rt_action == Super29RtWalk::Action::ReturnStand) {
          if (apply_event("/stand_mode")) {
            rt_walk_.Cancel();
          }
        } else if (rt_action == Super29RtWalk::Action::FinishHold) {
          rt_walk_.Cancel();
          AIMRT_INFO("super_29: RT walk finished, holding super_29 zero-command stand");
        }
        rt_walk_controller_->SetAutomaticForward(rt_walk_.ForwardCommand());
      }

      if (lt_configured_) {
        bool lt_connected = false;
        if (lt_requested || lt_jog_.Active()) {
          std::lock_guard lock(pending_mutex_);
          lt_connected = lt_trigger_.Connected(now);
        }
        if (lt_requested && lt_connected && !rt_walk_.Active() &&
            state_machine_.GetCurrentState() == "stand") {
          if (rt_walk_controller_->SupportsInplace()) {
            if (apply_event("/super_29_mode")) {
              lt_jog_.Start(now);
              AIMRT_INFO("super_29: LT in-place jog started");
            }
          } else {
            AIMRT_WARN("super_29: LT in-place jog ignored: active model has no run_mode input (requires 469D)");
          }
        }
        const auto lt_action =
            lt_jog_.Update(now, lt_connected, rt_walk_controller_->ReadyForRtWalk());
        if (lt_action == Super29LtJog::Action::ReturnStand) {
          if (apply_event("/stand_mode")) {
            lt_jog_.Cancel();
          }
        } else if (lt_action == Super29LtJog::Action::FinishHold) {
          lt_jog_.Cancel();
          AIMRT_INFO("super_29: LT in-place jog finished, holding super_29 zero-command stand");
        }
        rt_walk_controller_->SetInplaceJog(lt_jog_.Active() && lt_jog_.InplaceJog());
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
    }
    AIMRT_INFO("Exit MainLoop.");
  } catch (const std::exception& e) {
    AIMRT_ERROR("Exit MainLoop with exception, {}", e.what());
    return false;
  }
  return true;
}

}  // namespace xyber_x1_infer::rl_control_module



