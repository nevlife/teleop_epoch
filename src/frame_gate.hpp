#ifndef TELEOP_EPOCH__FRAME_GATE_HPP_
#define TELEOP_EPOCH__FRAME_GATE_HPP_

#include <algorithm>
#include <chrono>
#include <optional>

namespace teleop_epoch
{

// Lets frames through at a target rate. A frame up to a quarter period early still passes, so a
// 30 Hz camera thinned to 15 Hz keeps every second frame despite jitter instead of skipping two.
class FrameGate
{
public:
  explicit FrameGate(std::chrono::nanoseconds period) : period_(period) {}

  bool pass(std::chrono::nanoseconds now)
  {
    if (next_due_ && now + period_ / 4 < *next_due_) {
      return false;
    }
    next_due_ = std::max(next_due_.value_or(now), now) + period_;
    return true;
  }

private:
  std::chrono::nanoseconds period_;
  std::optional<std::chrono::nanoseconds> next_due_;
};

}  // namespace teleop_epoch

#endif  // TELEOP_EPOCH__FRAME_GATE_HPP_
