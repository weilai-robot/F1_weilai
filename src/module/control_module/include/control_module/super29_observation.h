#pragma once

#include <algorithm>
#include <array>
#include <cstddef>

namespace xyber_x1_infer::rl_control_module {

class Super29Observation {
 public:
  static constexpr std::size_t kJoints = 29;
  static constexpr std::size_t kFrames = 5;
  static constexpr std::array<std::size_t, 5> kWidths{3, 3, kJoints, kJoints, kJoints};
  static constexpr std::size_t kFrameSize = 6 + 3 * kJoints;
  static constexpr std::size_t kInputSize = kFrames * kFrameSize + 3;
  using Frame = std::array<float, kFrameSize>;
  using Input = std::array<float, kInputSize>;

  void Reset() { next_ = 0; seeded_ = false; }

  void Push(const Frame& frame) {
    if (!seeded_) {
      frames_.fill(frame);
      seeded_ = true;
    }
    frames_[next_] = frame;
    next_ = (next_ + 1) % kFrames;
  }

  void Pack(const std::array<double, 3>& command, Input& input) const {
    auto output = input.begin();
    std::size_t offset = 0;
    for (const auto width : kWidths) {
      for (std::size_t i = 0; i < kFrames; ++i) {
        const auto& frame = frames_[(next_ + i) % kFrames];
        output = std::copy_n(frame.begin() + offset, width, output);
      }
      offset += width;
    }
    std::copy(command.begin(), command.end(), output);
  }

 private:
  std::array<Frame, kFrames> frames_{};
  std::size_t next_{};
  bool seeded_{};
};

}  // namespace xyber_x1_infer::rl_control_module
