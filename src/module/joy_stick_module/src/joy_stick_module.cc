// Copyright (c) 2023, AgiBot Inc.
// All rights reserved.
#include "joy_stick_module/joy_stick_module.h"

#include <algorithm>
#include <yaml-cpp/yaml.h>

#include "aimrt_module_ros2_interface/channel/ros2_channel.h"

// #include "Empty.aimrt_rpc.srv.h"
#include <geometry_msgs/msg/twist.hpp>
#include <std_msgs/msg/float32.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/string.hpp>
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

      // walk 速度来源开关：constant=固定速度指令 / gear=摇杆档位（按 X 进 walk 后生效）
      if (cfg_node["walk_cmd_source"]) {
        const auto src = cfg_node["walk_cmd_source"].as<std::string>();
        walk_cmd_source_constant_ = (src == "constant");
        AIMRT_INFO("[JoyStick] walk_cmd_source = {} ({})", src,
                   walk_cmd_source_constant_ ? "固定速度指令" : "摇杆档位遥控");
      }

      walk_active_sub_ = core_.GetChannelHandle().GetSubscriber("/walk_leg_active");
      const bool subscribed = aimrt::channel::Subscribe<std_msgs::msg::Bool>(
          walk_active_sub_, [this](const std::shared_ptr<const std_msgs::msg::Bool>& msg) {
            walk_mode_active_.store(msg->data);
          });
      AIMRT_CHECK_ERROR_THROW(subscribed, "Failed to subscribe to /walk_leg_active");
      walk_source_pub_ = core_.GetChannelHandle().GetPublisher("/walk_joystick_source");
      aimrt::channel::RegisterPublishType<std_msgs::msg::String>(walk_source_pub_);

      // prepare executor
      executor_ = core_.GetExecutorManager().GetExecutor("joy_stick_pub_thread");
      AIMRT_CHECK_ERROR_THROW(executor_, "Can not get executor 'joy_stick_pub_thread'.");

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
          publisher.pub = core_.GetChannelHandle().GetPublisher(publisher.topic_name);
          aimrt::channel::RegisterPublishType<geometry_msgs::msg::Twist>(publisher.pub);
          if (pub["velocity_limit_lb"] && pub["velocity_limit_ub"]) {
            publisher.pub_limiter = core_.GetChannelHandle().GetPublisher(publisher.topic_name + "_limiter");
            aimrt::channel::RegisterPublishType<geometry_msgs::msg::Twist>(publisher.pub_limiter);

            auto lb = pub["velocity_limit_lb"].as<std::vector<double>>();
            auto ub = pub["velocity_limit_ub"].as<std::vector<double>>();
            array_t lb_array = Eigen::Map<array_t>(lb.data(), lb.size());
            array_t ub_array = Eigen::Map<array_t>(ub.data(), ub.size());
            limiter_ = std::make_shared<JoyVelLimiter>(pub["axis"].size(), 1.0 / freq_, lb_array, ub_array);
          }
          // 固定速度（walk_cmd_source=constant 时生效，忽略摇杆轴）
          if (pub["constant_velocity"]) {
            publisher.use_constant_velocity = true;
            for (const auto& kv : pub["constant_velocity"]) {
              publisher.constant_velocity[kv.first.as<std::string>()] = kv.second.as<double>();
            }
          }
          // 摇杆档位（每轴一档：推过死区=档位速度、回中=0）
          if (pub["gear_mode"] && pub["gear_mode"]["enabled"] && pub["gear_mode"]["enabled"].as<bool>()) {
            auto g = pub["gear_mode"];
            gear_mode_.enabled = true;
            gear_mode_.deadzone    = g["deadzone"].as<double>();
            gear_mode_.x_scale     = g["x_scale"].as<double>();
            gear_mode_.x_neg_scale = g["x_neg_scale"].as<double>();
            gear_mode_.y_scale     = g["y_scale"].as<double>();
            gear_mode_.y_neg_scale = g["y_neg_scale"].as<double>();
            gear_mode_.z_scale     = g["z_scale"].as<double>();
            gear_mode_.z_neg_scale = g["z_neg_scale"].as<double>();
            AIMRT_INFO("[JoyStick] Gear mode ON: deadzone={}, x={:+.2f} y={:+.2f} z={:+.2f}",
                       gear_mode_.deadzone, gear_mode_.x_scale, gear_mode_.y_scale, gear_mode_.z_scale);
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
  geometry_msgs::msg::Twist vel_msgs;
  std_msgs::msg::String walk_source;
  walk_source.data = walk_cmd_source_constant_ ? "constant" : "gear";
  std::vector<int32_t> previous_buttons;
  bool was_connected = false;
  bool was_walking = false;
  bool walk_requested = false;

  auto publish_zero = [this]() {
    const geometry_msgs::msg::Twist zero{};
    for (const auto& pub : twist_pubs_) {
      aimrt::channel::Publish<geometry_msgs::msg::Twist>(pub.pub, zero);
      if (pub.pub_limiter) aimrt::channel::Publish<geometry_msgs::msg::Twist>(pub.pub_limiter, zero);
    }
  };
  auto publish_stand = [&]() {
    const auto stand = std::find_if(float_pubs_.begin(), float_pubs_.end(),
        [](const FloatPub& pub) { return pub.topic_name == "/stand_mode"; });
    if (stand != float_pubs_.end()) {
      aimrt::channel::Publish<std_msgs::msg::Float32>(stand->pub, button_msgs);
    }
  };
  auto pressed = [](const auto& buttons, const auto& ids) {
    return !ids.empty() && std::all_of(ids.begin(), ids.end(), [&](size_t id) {
      return id < buttons.size() && buttons[id];
    });
  };

  while (run_flag_.load()) {
    JoyStruct joy_data;
    joy_->GetJoyData(joy_data);
    const bool connected = !joy_data.buttons.empty() && !joy_data.axis.empty();
    const bool walking = walk_mode_active_.load();
    if (!connected) {
      if (was_connected) {
        publish_zero();
        if (walking || walk_requested) publish_stand();
      }
      walk_requested = false;
      previous_buttons.clear();
    } else if (!was_connected) {
      // 重连时必须先松键，再按 X 发起新一轮。
      previous_buttons.assign(joy_data.buttons.begin(), joy_data.buttons.end());
    }
    if (was_walking && !walking) {
      walk_requested = false;
      if (connected) publish_zero();
    }
    was_connected = connected;
    was_walking = walking;
    aimrt::channel::Publish<std_msgs::msg::String>(walk_source_pub_, walk_source);

    bool mode_change = false;
    if (connected) {
      for (const auto& pub : float_pubs_) {
        if (!pressed(joy_data.buttons, pub.buttons) || pressed(previous_buttons, pub.buttons)) continue;
        mode_change = true;
        if (pub.topic_name == "/walk_mode" && walking) {
          walk_requested = false;
          publish_zero();
          publish_stand();
        } else {
          walk_requested = pub.topic_name == "/walk_mode";
          if (!walk_requested && walking) publish_zero();
          aimrt::channel::Publish<std_msgs::msg::Float32>(pub.pub, button_msgs);
        }
        break;
      }
      previous_buttons.assign(joy_data.buttons.begin(), joy_data.buttons.end());
    }

    for (const auto& twist_pub : twist_pubs_) {
      const bool use_fixed_speed = twist_pub.use_constant_velocity && walk_cmd_source_constant_;
      const bool manual = !use_fixed_speed && pressed(joy_data.buttons, twist_pub.buttons);
      const bool ret = connected && !mode_change && ((walk_requested && walking) || manual);
      if (ret) {
        if (use_fixed_speed) {
          // 固定速度模式：忽略摇杆轴，直接发布预设速度
          vel_msgs = geometry_msgs::msg::Twist{};
          const auto& cv = twist_pub.constant_velocity;
          if (cv.count("linear-x"))  vel_msgs.linear.x  = cv.at("linear-x");
          if (cv.count("linear-y"))  vel_msgs.linear.y  = cv.at("linear-y");
          if (cv.count("linear-z"))  vel_msgs.linear.z  = cv.at("linear-z");
          if (cv.count("angular-x")) vel_msgs.angular.x = cv.at("angular-x");
          if (cv.count("angular-y")) vel_msgs.angular.y = cv.at("angular-y");
          if (cv.count("angular-z")) vel_msgs.angular.z = cv.at("angular-z");
          aimrt::channel::Publish<geometry_msgs::msg::Twist>(twist_pub.pub, vel_msgs);
          if (twist_pub.pub_limiter) {
            aimrt::channel::Publish<geometry_msgs::msg::Twist>(twist_pub.pub_limiter, vel_msgs);
          }
        } else if (limiter_ && std::all_of(twist_pub.axis.begin(), twist_pub.axis.end(),
                       [&](const auto& axis) { return axis.second < joy_data.axis.size(); })) {
          // 摇杆轴控制（gear 模式：轴值 → 档位速度，推过死区=档位、回中=0）
          vel_msgs = geometry_msgs::msg::Twist{};
          array_t target_pos;
          target_pos.resize(twist_pub.axis.size());
          int32_t idx = 0;

          if (twist_pub.axis.find("linear-x") != twist_pub.axis.end()) {
            vel_msgs.linear.x = joy_data.axis[twist_pub.axis.at("linear-x")];
            if (gear_mode_.enabled) {
              vel_msgs.linear.x = GearMapAxis(vel_msgs.linear.x, gear_mode_.deadzone,
                                              gear_mode_.x_scale, gear_mode_.x_neg_scale);
            }
            target_pos[idx++] = vel_msgs.linear.x;
          }
          if (twist_pub.axis.find("linear-y") != twist_pub.axis.end()) {
            vel_msgs.linear.y = joy_data.axis[twist_pub.axis.at("linear-y")];
            if (gear_mode_.enabled) {
              vel_msgs.linear.y = GearMapAxis(vel_msgs.linear.y, gear_mode_.deadzone,
                                              gear_mode_.y_scale, gear_mode_.y_neg_scale);
            }
            target_pos[idx++] = vel_msgs.linear.y;
          }
          if (twist_pub.axis.find("linear-z") != twist_pub.axis.end()) {
            vel_msgs.linear.z = joy_data.axis[twist_pub.axis.at("linear-z")];
            target_pos[idx++] = vel_msgs.linear.z;
          }
          if (twist_pub.axis.find("angular-x") != twist_pub.axis.end()) {
            vel_msgs.angular.x = joy_data.axis[twist_pub.axis.at("angular-x")];
            target_pos[idx++] = vel_msgs.angular.x;
          }
          if (twist_pub.axis.find("angular-y") != twist_pub.axis.end()) {
            vel_msgs.angular.y = joy_data.axis[twist_pub.axis.at("angular-y")];
            target_pos[idx++] = vel_msgs.angular.y;
          }
          if (twist_pub.axis.find("angular-z") != twist_pub.axis.end()) {
            vel_msgs.angular.z = joy_data.axis[twist_pub.axis.at("angular-z")];
            if (gear_mode_.enabled) {
              vel_msgs.angular.z = GearMapAxis(vel_msgs.angular.z, gear_mode_.deadzone,
                                               gear_mode_.z_scale, gear_mode_.z_neg_scale);
            }
            target_pos[idx++] = vel_msgs.angular.z;
          }
          aimrt::channel::Publish<geometry_msgs::msg::Twist>(twist_pub.pub, vel_msgs);

          array_t state = limiter_->update(target_pos);
          idx = 0;
          if (twist_pub.axis.find("linear-x") != twist_pub.axis.end()) {
            vel_msgs.linear.x = state[idx++];
          }
          if (twist_pub.axis.find("linear-y") != twist_pub.axis.end()) {
            vel_msgs.linear.y = state[idx++];
          }
          if (twist_pub.axis.find("linear-z") != twist_pub.axis.end()) {
            vel_msgs.linear.z = state[idx++];
          }
          if (twist_pub.axis.find("angular-x") != twist_pub.axis.end()) {
            vel_msgs.angular.x = state[idx++];
          }
          if (twist_pub.axis.find("angular-y") != twist_pub.axis.end()) {
            vel_msgs.angular.y = state[idx++];
          }
          if (twist_pub.axis.find("angular-z") != twist_pub.axis.end()) {
            vel_msgs.angular.z = state[idx++];
          }
          aimrt::channel::Publish<geometry_msgs::msg::Twist>(twist_pub.pub_limiter, vel_msgs);
        }
      }
    }

    for (const auto& srv_client : srv_clients_) {
      if (connected && pressed(joy_data.buttons, srv_client.buttons)) {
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
