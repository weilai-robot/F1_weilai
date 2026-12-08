#pragma once
#include <onnxruntime/onnxruntime_cxx_api.h>
#include <array>
#include <atomic>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <set>
#include <string>
#include <thread>
#include <unordered_map>
#include <vector>

#include "control_module/controller_base.h"
#include "control_module/data_file_logger.h"
#include "control_module/rotation_tools.h"

namespace xyber_x1_infer::dcu_driver_module {
class AnkleTargetLimiter;
}

namespace xyber_x1_infer::rl_control_module {

enum class JoystickCmdSource { kUnknown, kConstant, kGear };

class RLController : public ControllerBase {
 public:
  RLController(bool use_sim_handles, int control_frequency);
  ~RLController() override;

  void Init(const YAML::Node &cfg_node) override;
  void RestartController() override;

  void Update() override;
  my_ros2_proto::msg::JointCommand GetJointCmdData() override;
  void SetTransitionStartCommand(const my_ros2_proto::msg::JointCommand &prev_cmd, int32_t freq) override;

  // walk_diag CSV：控制线程仅采样入队，后台线程写盘（进入 r31 行走触发，退出/达上限关闭）
  void SetLoggingActive(bool active, const char* end_reason = "session_end");
  void RecordPublishedCommand(const my_ros2_proto::msg::JointCommand &cmd,
                              const std::unordered_map<std::string, int> &joint_indices,
                              JoystickCmdSource joystick_cmd_source);
  void StopLoggingWorker();

 private:
  void LoadModel();
  void UpdateStateEstimation();
  void ComputeObservation();
  void ComputeActions();
  void UpdateAnkleTargets();
  void StartLoggingWorker();
  void LoggingWorkerLoop();
  void DrainDiagBuffer();
  struct TmSessionEnd;
  void DrainTmBuffer(bool allow_test_stall);
  void FinalizeDiagLogging(const char *reason);
  void FinalizeTmLogging(const TmSessionEnd &end);
  bool EnqueueDiagFrame(const my_ros2_proto::msg::JointCommand &cmd,
                        const std::unordered_map<std::string, int> &joint_indices,
                        JoystickCmdSource joystick_cmd_source, uint64_t session_id,
                        int64_t timestamp_ns);
  bool EnqueueTmFrame(uint64_t session_id, int64_t timestamp_ns);
  void BeginTmSession(uint64_t session_id);
  void FinishTmSession(const char *reason);
  void ReportTmQueueOverflow();

 private:
  struct WalkStepConf {
    double action_scale;
    int decimation;
    int history_stride;  // 100Hz: 每 history_stride 个推理拍入一次观测历史(2 => 20ms)
    double cycle_time;
    bool sw_mode;
    double cmd_threshold;
    double cmd_timeout_s;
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
    bool enabled = true;  // 兼容字段：未单独配置 serial/ankle 时作为两路默认
    bool serial_enabled = true;   // 串联关节位置目标 LPF
    bool ankle_enabled = true;    // 并联踝力矩 LPF（辨识版训练侧为 7ms 低通，上机单独确认）
    double ankle_wc = 100.0;      // 踝力矩 LPF 截止频率（缺省同 wc）
    double ankle_ts = 0.001;      // 踝力矩 LPF 采样周期（缺省同 ts）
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
  const int control_frequency_;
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
  int history_len_{0};  // (num_hist-1)*history_stride+1：每推理拍 append 一帧，取 [::stride]
  struct Proprioception {
    vector_t joint_pos;
    vector_t joint_vel;
    vector_t joint_effort;
    vector3_t base_ang_vel;
    vector3_t base_euler_xyz;
    vector3_t projected_gravity;
    quaternion_t imu_quat;
    vector3_t imu_accel;
  } propri_;

  // other
  int64_t loop_count_;
  double phase_time_{0.0};  // r31/100Hz: 相位按策略步累计，站立时清零
  bool r31_mode_{false};    // 步进相位 + 进入/重入清零历史(零前缀)；100Hz 四模型沿用
  std::string model_label_;  // 启动日志/CSV 标识（如 r14_6000），缺省空
  bool force_infer_{false}; // 重入后首个周期强制先做观测初始化+推理
  std::vector<digital_lp_filter<double>> low_pass_filters_;        // 串联位置 LPF
  std::vector<digital_lp_filter<double>> ankle_low_pass_filters_;  // 并联踝力矩 LPF
  std::atomic_bool is_first_frame_{true};

  // ===================== walk_diag CSV（后台线程写盘） =====================
  struct DiagFrame {
    int64_t timestamp_ns{0};
    uint64_t session_id{0};
    int sample_index{0};
    bool policy_inference{false};
    JoystickCmdSource joystick_cmd_source{JoystickCmdSource::kUnknown};
    double phase_sin{0.0};
    double phase_cos{0.0};
    double cmd_linear_x{0.0};
    double cmd_linear_y{0.0};
    double cmd_angular_z{0.0};
    double base_euler_x{0.0};
    double base_euler_y{0.0};
    double base_euler_z{0.0};
    double base_ang_vel_x{0.0};
    double base_ang_vel_y{0.0};
    double base_ang_vel_z{0.0};
    double imu_quat_w{0.0};
    double imu_quat_x{0.0};
    double imu_quat_y{0.0};
    double imu_quat_z{0.0};
    double imu_gyro_x{0.0};
    double imu_gyro_y{0.0};
    double imu_gyro_z{0.0};
    double imu_accel_x{0.0};
    double imu_accel_y{0.0};
    double imu_accel_z{0.0};
    int clip_count{0};
    std::vector<float> actions;
    std::vector<double> joint_pos;
    std::vector<double> joint_vel;
    std::vector<double> joint_effort;
    std::vector<double> pos_des_raw;  // r31 目标（滤波前）
    std::vector<double> pos_des_lpf;  // r31 目标（滤波后）
    std::array<std::array<double, 2>, 2> ankle_pd_targets{};
    std::vector<double> tau_des_raw;
    std::vector<double> tau_des_lpf;
    std::vector<double> pub_pos;      // 过渡后实际发布的位置
    std::vector<double> pub_kp;
    std::vector<double> pub_kd;
    std::vector<double> pub_eff;
    std::vector<int> is_parallel;
    // 电机侧力矩（来自 /actuator_cmd、/actuator_states）
    std::vector<std::string> actuator_names;
    std::vector<double> actuator_cmd_effort;
    std::vector<double> actuator_state_effort;
  };

  std::thread log_worker_thread_;
  std::atomic_bool log_worker_running_{false};
  std::atomic_bool log_worker_started_{false};

  DataFileLogger diag_logger_;
  bool diag_logging_enabled_{false};
  bool diag_logging_triggered_{false};
  bool diag_pending_frame_{false};
  bool diag_policy_inference_{false};
  bool diag_record_every_control_tick_{false};
  int diag_sample_count_{0};  // 控制线程持有
  uint64_t diag_next_session_{0};  // 控制线程持有
  std::atomic<uint64_t> diag_active_session_{0};
  uint64_t diag_file_session_{0};  // 写盘线程持有
  int diag_log_count_{0};
  int diag_log_max_count_{0};
  std::string diag_log_dir_;
  std::string diag_mode_label_{"walk_leg"};
  std::vector<std::string> diag_file_actuator_names_;  // 开文件时冻结的电机列名
  std::atomic_size_t diag_dropped_count_{0};

  std::vector<DiagFrame> diag_ring_;
  std::atomic<size_t> diag_write_idx_{0};
  std::atomic<size_t> diag_read_idx_{0};

  // ===================== ONNX 输入 .bin（与 X1 tm_obs_input 同格式，进入行走触发） =====================
  struct TmFrame {
    int64_t timestamp_ns{0};
    uint64_t session_id{0};
    std::vector<float> observations;  // 实际送入 ONNX 的输入帧（历史抽帧+裁剪后）
  };

  struct TmSessionEnd {
    uint64_t session_id{0};
    uint64_t attempted{0};
    uint64_t dropped{0};
    uint64_t frames_enqueued{0};  // 此会话结束时，全局已入队的帧数
    const char *reason{nullptr};
  };

  DataFileLogger tm_logger_;
  bool tm_logging_enabled_{false};
  int tm_log_max_count_{0};
  std::string tm_log_dir_;
  bool tm_file_open_{false};       // 以下由写盘线程持有
  uint64_t tm_written_{0};
  uint64_t tm_frames_drained_{0};
  uint64_t tm_file_session_{0};
  std::string tm_current_file_;
  const char *tm_file_error_{nullptr};

  uint64_t tm_sample_session_{0};  // 以下计数由控制线程持有
  uint64_t tm_sample_count_{0};
  uint64_t tm_dropped_{0};
  uint64_t tm_frames_enqueued_{0};

  // 独立单生产者/单消费者队列。开始采样前确保有空位供本会话收尾。
  static constexpr size_t kTmSessionEndCapacity = 64;
  std::array<TmSessionEnd, kTmSessionEndCapacity> tm_session_ends_{};
  std::atomic<size_t> tm_end_write_idx_{0};
  std::atomic<size_t> tm_end_read_idx_{0};
  std::atomic<uint64_t> tm_skipped_sessions_{0};

  // 故障注入（env F1_TM_TEST_STALL_MS>0）：新会话开文件前暂停 .bin 排空，
  // 用于复现"首次开文件前环形缓冲已满"的丢帧场景；默认 0 关闭。
  std::chrono::milliseconds tm_test_stall_ms_{0};
  uint64_t tm_stalled_session_{0};  // 写盘线程持有：已注入过的会话
  std::chrono::steady_clock::time_point tm_stall_until_{};
  bool tm_stall_active_{false};

  std::vector<TmFrame> tm_ring_;
  std::atomic<size_t> tm_write_idx_{0};
  std::atomic<size_t> tm_read_idx_{0};

  std::vector<double> pd_pos_des_raw_;
  std::vector<double> pd_pos_des_lpf_;
  std::unique_ptr<dcu_driver_module::AnkleTargetLimiter> ankle_target_limiter_;
  std::array<std::array<int, 2>, 2> ankle_target_indices_{};  // left/right, pitch/roll
  std::vector<double> limited_ankle_targets_;
  std::vector<double> pd_tau_des_raw_;
  std::vector<double> pd_tau_des_lpf_;
  std::vector<int> pd_is_parallel_;

  double obs_phase_sin_{0.0};
  double obs_phase_cos_{1.0};
  double obs_cmd_linear_x_{0.0};
  double obs_cmd_linear_y_{0.0};
  double obs_cmd_angular_z_{0.0};
};

}  // namespace xyber_x1_infer::rl_control_module
