#pragma once

#include <atomic>
#include <chrono>
#include <cstdint>
#include <memory>
#include <mutex>
#include <set>
#include <string>
#include <vector>
#include "aimrt_module_cpp_interface/module_base.h"
#include "control_module/pd_controller.h"
#include "control_module/rl_controller.h"
#include "control_module/state_machine.h"
#include "control_module/super29_controller.h"
#include "control_module/super29_rt_walk.h"
// #include "control_module/joint_groups.h"

using namespace std::chrono;

namespace xyber_x1_infer::rl_control_module {

class ControlModule : public aimrt::ModuleBase {
 public:
  ControlModule() = default;
  ~ControlModule() override = default;
  [[nodiscard]] aimrt::ModuleInfo Info() const override {
    return aimrt::ModuleInfo{.name = "ControlModule"};
  }
  bool Initialize(aimrt::CoreRef core) override;
  bool Start() override;
  void Shutdown() override;

 private:
  bool MainLoop();

 private:
  aimrt::CoreRef core_;
  aimrt::executor::ExecutorRef executor_;

  std::vector<aimrt::channel::SubscriberRef> subs_;
  aimrt::channel::PublisherRef joint_cmd_pub_;

  StateMachine state_machine_;
  std::set<std::string> trigger_topics_;//// 添加重复的 trigger_topic 会报错，这里用 set 来存储
  std::map<std::string, std::shared_ptr<ControllerBase>> controller_map_;
  std::unordered_map<std::string, int> joint_state_index_map_;
  std::vector<std::string> joint_state_names_;
  std::mutex joint_state_map_mutex_;
  std::unordered_map<std::string, int> joint_cmd_index_map_;
  std::map<std::string, double> joint_offset_map_;

  bool use_sim_handles_;
  int32_t freq_;
  int32_t rt_priority_{};  // rl_control_pub_thread 实时优先级（SCHED_FIFO）
  int32_t bind_cpu_{};     // rl_control_pub_thread 绑核
  std::atomic_bool run_flag_{true};
  std::mutex pending_mutex_;
  std::vector<std::string> pending_events_;
  std::atomic_bool pending_switch_{false};
  time_point<high_resolution_clock> last_trigger_time_;
  std::shared_ptr<Super29Controller> rt_walk_controller_;
  Super29RtTrigger rt_trigger_;
  bool rt_requested_{};
  Super29RtWalk rt_walk_;
  // 手柄与外部导航速度仲裁：手柄 /super_29_joy_vel 活跃时压制外部 /cmd_vel_limiter，
  // 松开 LB 后维持 holdoff 窗口避免立刻切回旧导航指令。
  std::atomic<int64_t> super29_joy_override_until_ns_{0};
  std::atomic<bool> super29_joy_override_active_{false};
  int64_t super29_joy_override_holdoff_ns_{500'000'000};
};

}  // namespace xyber_x1_infer::rl_control_module
