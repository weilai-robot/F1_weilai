// Copyright (c) 2023, AgiBot Inc.
// All rights reserved.
#include "joy_stick_module/joy_stick_module.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <stdexcept>
#include <utility>

#include <yaml-cpp/yaml.h>

#include "aimrt_module_ros2_interface/channel/ros2_channel.h"

// #include "Empty.aimrt_rpc.srv.h"
#include <geometry_msgs/msg/twist.hpp>
#include <std_msgs/msg/float32.hpp>
#include <std_srvs/srv/empty.hpp>

namespace xyber_x1_infer::joy_stick_module {

bool JoyStickModule::Initialize(aimrt::CoreRef core) {
  // Save aimrt framework handle
  core_ = core;
  joy_ = std::make_shared<Joy>();

  try {
    // Read cfg
    auto file_path = core_.GetConfigurator().GetConfigFilePath();
    if (!file_path.empty()) {
      YAML::Node cfg_node = YAML::LoadFile(file_path.data());
      freq_ = cfg_node["freq"].as<uint32_t>();

      // prepare executor
      executor_ = core_.GetExecutorManager().GetExecutor("joy_stick_pub_thread");
      AIMRT_CHECK_ERROR_THROW(executor_, "Can not get executor 'joy_stick_pub_thread'.");

      if (cfg_node["rt_walk_trigger_topic"]) {
        const auto topic = cfg_node["rt_walk_trigger_topic"].as<std::string>();
        rt_trigger_pub_ = core_.GetChannelHandle().GetPublisher(topic);
        aimrt::channel::RegisterPublishType<std_msgs::msg::Float32>(rt_trigger_pub_);
      }

      if (cfg_node["lt_jog_trigger_topic"]) {
        const auto topic = cfg_node["lt_jog_trigger_topic"].as<std::string>();
        lt_trigger_pub_ = core_.GetChannelHandle().GetPublisher(topic);
        aimrt::channel::RegisterPublishType<std_msgs::msg::Float32>(lt_trigger_pub_);
      }

      if (cfg_node["float_pubs"]) {
        for (const auto& pub : cfg_node["float_pubs"]) {
          FloatPub publisher;
          publisher.topic_name = pub["topic_name"].as<std::string>();
          publisher.buttons = pub["buttons"].as<std::vector<uint8_t>>();
          publisher.pub = core_.GetChannelHandle().GetPublisher(publisher.topic_name);
          aimrt::channel::RegisterPublishType<std_msgs::msg::Float32>(publisher.pub);
          float_pubs_.push_back(std::move(publisher));
        }
      }
      if (cfg_node["twist_pubs"]) {
        for (const auto& pub : cfg_node["twist_pubs"]) {
          TwistPub publisher;
          publisher.topic_name = pub["topic_name"].as<std::string>();
          publisher.buttons = pub["buttons"].as<std::vector<uint8_t>>();
          publisher.axis = pub["axis"].as<std::map<std::string, uint8_t>>();
          if (pub["forward_speed_range"]) {
            const auto range = pub["forward_speed_range"].as<std::vector<double>>();
            if (range.size() != 2 || !std::isfinite(range[0]) || !std::isfinite(range[1]) ||
                range[0] <= 0.0 || range[0] > range[1] || !publisher.axis.contains("linear-x")) {
              throw std::runtime_error("forward_speed_range requires linear-x and two ordered positive speeds");
            }
            publisher.forward_speed_range = std::array{range[0], range[1]};
          }
          publisher.pub = core_.GetChannelHandle().GetPublisher(publisher.topic_name);
          aimrt::channel::RegisterPublishType<geometry_msgs::msg::Twist>(publisher.pub);
          if (pub["velocity_limit_lb"] && pub["velocity_limit_ub"]) {
            publisher.pub_limiter = core_.GetChannelHandle().GetPublisher(publisher.topic_name + "_limiter");
            aimrt::channel::RegisterPublishType<geometry_msgs::msg::Twist>(publisher.pub_limiter);

            auto lb = pub["velocity_limit_lb"].as<std::vector<double>>();
            auto ub = pub["velocity_limit_ub"].as<std::vector<double>>();
            array_t lb_array = Eigen::Map<array_t>(lb.data(), lb.size());
            array_t ub_array = Eigen::Map<array_t>(ub.data(), ub.size());
            publisher.limiter = std::make_shared<JoyVelLimiter>(pub["axis"].size(), 1.0 / freq_,
                                                                lb_array, ub_array);
          }
          twist_pubs_.push_back(std::move(publisher));
        }
      }
      if (cfg_node["rpc_clients"]) {
        for (const auto& rpc : cfg_node["rpc_clients"]) {
          ServiceClient clent;
          clent.service_name = rpc["service_name"].as<std::string>();
          clent.buttons = rpc["buttons"].as<std::vector<uint8_t>>();
          clent.interface_type = rpc["interface_type"].as<std::string>();
          srv_clients_.push_back(clent);
          // TODO: prepare rpc
          // std_srvs::srv::RegisterEmptyClientFunc(core_.GetRpcHandle(), clent.service_name);
        }
      }
    }
    AIMRT_INFO("Init succeeded.");
    return true;
  } catch (const std::exception& e) {
    AIMRT_ERROR("Init failed, {}", e.what());
    return false;
  }
}

bool JoyStickModule::Start() {
  executor_.Execute([this]() { MainLoop(); });

  AIMRT_INFO("Started succeeded.");
  return true;
}

void JoyStickModule::Shutdown() {
  run_flag_ = false;
  stop_sig_.get_future().wait();

  AIMRT_INFO("Shutdown succeeded.");
}

void JoyStickModule::MainLoop() {
  // TODO: prepare rpc
  // std_srvs::srv::EmptySyncProxy rpc_proxy(core_.GetRpcHandle());
  std_msgs::msg::Float32 button_msgs;
  while (run_flag_.load()) {
    JoyStruct joy_data;
    joy_->GetJoyData(joy_data);

    if (rt_trigger_pub_) {
      std_msgs::msg::Float32 trigger;
      // A negative sample marks a disconnected or unmapped controller.
      trigger.data = joy_data.right_trigger.value_or(-1.0f);
      aimrt::channel::Publish<std_msgs::msg::Float32>(rt_trigger_pub_, trigger);
    }

    if (lt_trigger_pub_) {
      std_msgs::msg::Float32 trigger;
      // A negative sample marks a disconnected or unmapped controller.
      trigger.data = joy_data.left_trigger.value_or(-1.0f);
      aimrt::channel::Publish<std_msgs::msg::Float32>(lt_trigger_pub_, trigger);
    }

    for (auto float_pub : float_pubs_) {
      bool ret = true;
      for (auto button : float_pub.buttons) {
        if (button >= joy_data.buttons.size()) {
          ret = false;
          break;
        }
        ret &= joy_data.buttons[button];
      }
      if (ret) {
        aimrt::channel::Publish<std_msgs::msg::Float32>(float_pub.pub, button_msgs);
      }
    }

    for (const auto& twist_pub : twist_pubs_) {
      bool ret = true;
      for (auto button : twist_pub.buttons) {
        if (button >= joy_data.buttons.size()) {
          ret = false;
          break;
        }
        ret &= joy_data.buttons[button];
      }
      for (const auto& [_, axis] : twist_pub.axis) {
        ret &= axis < joy_data.axis.size();
      }

      geometry_msgs::msg::Twist message;
      const std::array<std::pair<const char*, double*>, 6> fields{{
          {"linear-x", &message.linear.x}, {"linear-y", &message.linear.y},
          {"linear-z", &message.linear.z}, {"angular-x", &message.angular.x},
          {"angular-y", &message.angular.y}, {"angular-z", &message.angular.z},
      }};
      array_t target = array_t::Zero(twist_pub.axis.size());
      int idx = 0;
      for (const auto& [name, value] : fields) {
        const auto axis = twist_pub.axis.find(name);
        if (axis != twist_pub.axis.end()) {
          double input = ret ? joy_data.axis[axis->second] : 0.0;
          if (value == &message.linear.x && input > 0.0 && twist_pub.forward_speed_range) {
            const auto& [min_speed, max_speed] = *twist_pub.forward_speed_range;
            input = std::lerp(min_speed, max_speed, std::min(input, 1.0));
          }
          *value = target[idx++] = input;
        }
      }
      aimrt::channel::Publish<geometry_msgs::msg::Twist>(twist_pub.pub, message);
      if (twist_pub.limiter) {
        if (ret) {
          const array_t state = twist_pub.limiter->update(target);
          idx = 0;
          for (const auto& [name, value] : fields) {
            if (twist_pub.axis.contains(name)) {
              *value = state[idx++];
            }
          }
        } else {
          // Releasing the enable button sends zero and clears the limiter state.
          twist_pub.limiter->reset();
        }
        aimrt::channel::Publish<geometry_msgs::msg::Twist>(twist_pub.pub_limiter, message);
      }
    }

    for (auto srv_client : srv_clients_) {
      bool ret = true;
      for (auto button : srv_client.buttons) {
        ret &= joy_data.buttons[button];
      }
      if (ret) {
        std::string cmd = "ros2 service call /" + srv_client.service_name + " " +
                          srv_client.interface_type + " > /dev/null &";
        int ret = system(cmd.data());
        AIMRT_INFO("Call /reset_word");
        // TODO: call rpc
        // rpc_proxy.SetServiceName("reset_world");
        // auto status = rpc_proxy.Empty(req, rsp);
        // if (status.OK()) {
        //   AIMRT_INFO("GetFooData success rsp: {}", std_srvs::srv::to_yaml(rsp));
        // } else {
        //   AIMRT_WARN("Call GetFooData failed, status: {}", status.ToString());
        // }
      }
    }

    std::this_thread::sleep_for(std::chrono::milliseconds(1000 / freq_));
  }

  stop_sig_.set_value();
}

}  // namespace xyber_x1_infer::joy_stick_module
