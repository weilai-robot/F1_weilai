#include "control_module/super29_diagnostics.h"

#include <chrono>
#include <cstdio>
#include <ctime>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <limits>
#include <utility>

#include "control_module/global.h"

namespace xyber_x1_infer::rl_control_module {
namespace {

using namespace std::chrono_literals;
static_assert(sizeof(float) == 4 && std::numeric_limits<float>::is_iec559);

// 将纳秒 Unix 时间戳格式化为本地可读时间 YYYYMMDD_HHMMSS（如 20261210_103729）。
std::string FormatSessionStamp(std::int64_t unix_ns) {
  const std::time_t sec = static_cast<std::time_t>(unix_ns / 1000000000LL);
  std::tm local_tm{};
#if defined(_WIN32)
  const bool ok = localtime_s(&local_tm, &sec) == 0;
#else
  const bool ok = localtime_r(&sec, &local_tm) != nullptr;
#endif
  if (!ok) {
    return std::to_string(unix_ns);
  }
  char buf[32]{};
  if (std::snprintf(buf, sizeof(buf), "%04d%02d%02d_%02d%02d%02d",
                    local_tm.tm_year + 1900, local_tm.tm_mon + 1, local_tm.tm_mday,
                    local_tm.tm_hour, local_tm.tm_min, local_tm.tm_sec) <= 0) {
    return std::to_string(unix_ns);
  }
  return std::string(buf);
}

void WriteHeader(std::ostream& csv, const std::vector<std::string>& names) {
  csv << "bin_index,requested_frame,timestamp_ns,elapsed_s,inference_ms,inference_valid,joy_fresh"
         ",requested_vx,requested_vy,requested_wz,cmd_vx,cmd_vy,cmd_wz"
         ",imu_qw,imu_qx,imu_qy,imu_qz,imu_gyro_x,imu_gyro_y,imu_gyro_z"
         ",imu_accel_x,imu_accel_y,imu_accel_z,gravity_b_x,gravity_b_y,gravity_b_z"
         ",angular_velocity_b_x,angular_velocity_b_y,angular_velocity_b_z";
  for (const auto* prefix : {"action", "q", "dq", "effort", "target_raw", "target_limited",
                             "prev_cmd_position", "prev_cmd_velocity", "prev_cmd_effort",
                             "prev_cmd_kp", "prev_cmd_kd"}) {
    for (const auto& name : names) {
      csv << ',' << prefix << '_' << name;
    }
  }
  csv << ",actuator_cmd_age_ms,actuator_state_age_ms";
  for (const auto* prefix : {"actuator_cmd_effort", "actuator_state_effort"}) {
    for (const auto name : Super29DiagnosticFrame::kActuatorNames) {
      csv << ',' << prefix << '_' << name;
    }
  }
  csv << '\n';
}

void WriteRow(std::ostream& csv, std::size_t index, const Super29DiagnosticFrame& frame) {
  csv << index << ',' << frame.requested_frame << ',' << frame.timestamp_ns << ','
      << frame.elapsed_s << ',' << frame.inference_ms << ',' << frame.inference_valid << ','
      << frame.joy_fresh;
  const auto append = [&csv](const auto& values) {
    for (const auto value : values) {
      csv << ',' << value;
    }
  };
  append(frame.requested);
  append(frame.command);
  append(frame.imu_quaternion);
  append(frame.imu_gyro);
  append(frame.imu_accel);
  append(frame.gravity);
  append(frame.angular_velocity);
  append(frame.actions);
  append(frame.position);
  append(frame.velocity);
  append(frame.effort);
  append(frame.target_raw);
  append(frame.target_limited);
  append(frame.previous_cmd_position);
  append(frame.previous_cmd_velocity);
  append(frame.previous_cmd_effort);
  append(frame.previous_cmd_kp);
  append(frame.previous_cmd_kd);
  csv << ',' << frame.actuator_cmd_age_ms << ',' << frame.actuator_state_age_ms;
  append(frame.actuator_cmd_effort);
  append(frame.actuator_state_effort);
  csv << '\n';
}

}  // namespace

Super29Diagnostics::Super29Diagnostics(const std::vector<std::string>& joint_names,
                                       std::string model_tag)
    : joint_names_(joint_names), model_tag_(std::move(model_tag)), queue_(kQueueSize),
      worker_([this](std::stop_token stop) { Run(stop); }) {}

Super29Diagnostics::~Super29Diagnostics() {
  worker_.request_stop();
  wake_.release();
}

void Super29Diagnostics::Submit(const Super29DiagnosticFrame& frame) {
  const auto write = write_.load(std::memory_order_relaxed);
  const auto next = (write + 1) % kQueueSize;
  if (next == read_.load(std::memory_order_acquire)) {
    dropped_.fetch_add(1, std::memory_order_relaxed);
    return;
  }
  queue_[write] = frame;
  write_.store(next, std::memory_order_release);
  wake_.release();
}

void Super29Diagnostics::Run(std::stop_token stop) {
  namespace fs = std::filesystem;
  using Clock = std::chrono::steady_clock;
  const fs::path directory = "test_logs/data_csv";
  const fs::path bin_directory = directory / "t_m";
  std::ofstream csv;
  std::ofstream bin;
  std::int64_t session = 0;
  std::string session_stamp;
  std::size_t index = 0;
  bool failed = false;
  auto last_write = Clock::now();
  const auto close = [&] {
    if (!csv.is_open()) {
      return;
    }
    csv.close();
    bin.close();
    if (!csv || !bin) {
      failed = true;
      AIMRT_ERROR("super_29 diagnostics close failed for session {}", session_stamp);
    }
  };
  const auto open = [&] {
    std::error_code ec;
    fs::create_directories(bin_directory, ec);
    if (ec) {
      AIMRT_ERROR("super_29 diagnostics cannot create {}: {}", bin_directory.string(), ec.message());
      return false;
    }
    // 文件名包含模型标识与 ONNX 短哈希（例如 8.7_0a179bc4），便于事后直接溯源实验数据。
    const std::string tag_part = model_tag_.empty() ? "" : (model_tag_ + "_");
    if (index == 0) {
      // 首次建档使用本地可读时间 YYYYMMDD_HHMMSS；若同一秒内重入已存在同名文件则自动加序号防覆盖。
      const auto base_stamp = FormatSessionStamp(session);
      session_stamp = base_stamp;
      for (int suffix = 1;
           fs::exists(directory / ("walk_diag_super29_" + tag_part + session_stamp + ".csv"), ec) ||
           fs::exists(bin_directory / ("tm_obs_input_super29_" + tag_part + session_stamp + ".bin"), ec);
           ++suffix) {
        session_stamp = base_stamp + "_" + std::to_string(suffix);
      }
    }
    const auto csv_path = directory / ("walk_diag_super29_" + tag_part + session_stamp + ".csv");
    const auto bin_path = bin_directory / ("tm_obs_input_super29_" + tag_part + session_stamp + ".bin");
    const auto mode = index == 0 ? std::ios::trunc : std::ios::app;
    csv.open(csv_path, mode);
    bin.open(bin_path, mode | std::ios::binary);
    if (!csv || !bin) {
      AIMRT_ERROR("super_29 diagnostics cannot open {} and {}", csv_path.string(), bin_path.string());
      if (csv.is_open()) csv.close();
      if (bin.is_open()) bin.close();
      return false;
    }
    csv << std::setprecision(std::numeric_limits<double>::max_digits10);
    if (index == 0) {
      WriteHeader(csv, joint_names_);
      AIMRT_INFO("super_29 diagnostics: {} and {}", csv_path.string(), bin_path.string());
    }
    return true;
  };

  while (true) {
    if (!stop.stop_requested()) {
      wake_.try_acquire_for(100ms);
    }
    while (wake_.try_acquire()) {}
    auto read = read_.load(std::memory_order_relaxed);
    const auto write = write_.load(std::memory_order_acquire);
    while (read != write) {
      const auto frame = queue_[read];
      read = (read + 1) % kQueueSize;
      read_.store(read, std::memory_order_release);

      if (frame.mode_start_ns != session) {
        close();
        session = frame.mode_start_ns;
        session_stamp.clear();
        index = 0;
        failed = false;
      }
      if (failed) {
        continue;
      }
      if (!csv.is_open() && !open()) {
        failed = true;
        continue;
      }
      bin.write(reinterpret_cast<const char*>(frame.input.data()),
                frame.input.size() * sizeof(float));
      WriteRow(csv, index, frame);
      if (!csv || !bin) {
        failed = true;
        AIMRT_ERROR("super_29 diagnostics write failed for session {} at frame {}", session_stamp, index);
        close();
        continue;
      }
      ++index;
      last_write = Clock::now();
    }
    if (const auto dropped = dropped_.exchange(0, std::memory_order_relaxed); dropped != 0) {
      AIMRT_WARN("super_29 diagnostics queue dropped {} frames", dropped);
    }
    if (csv.is_open() && Clock::now() - last_write >= 500ms) {
      close();
    }
    if (stop.stop_requested() && read == write_.load(std::memory_order_acquire)) {
      close();
      return;
    }
  }
}

}  // namespace xyber_x1_infer::rl_control_module
