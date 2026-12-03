#pragma once

#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <mutex>
#include <string>
#include <string_view>

namespace xyber_x1_infer::rl_control_module {

// Thread-safe file writer owned by background diagnostic thread (keeps disk I/O off RT thread).
class DataFileLogger {
 public:
  DataFileLogger() = default;
  ~DataFileLogger();

  DataFileLogger(const DataFileLogger&) = delete;
  DataFileLogger& operator=(const DataFileLogger&) = delete;

  bool Open(const std::string& path, bool binary, bool append_newline);
  bool Close();
  bool Flush() const;
  bool IsOpen() const;

  bool WriteTextLine(std::string_view line) const;
  bool WriteRaw(const void* data, size_t size) const;

 private:
  bool Write(const char* data, size_t size) const;

  std::filesystem::path path_;
  bool binary_{false};
  bool append_newline_{false};
  mutable std::mutex mutex_;
  mutable std::ofstream stream_;
};

}  // namespace xyber_x1_infer::rl_control_module
