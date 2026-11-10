#ifndef TELEOP_EPOCH__CONTROL_LOGIC_HPP_
#define TELEOP_EPOCH__CONTROL_LOGIC_HPP_

#include "guard.hpp"
#include "messages.hpp"

#include <cstdint>
#include <optional>
#include <string>
#include <vector>

namespace teleop_epoch
{

// What a control event asks the node to do: drive (a zero motion halts at once instead of waiting
// for the base's own timeout) and tell the operator the arm state.
struct ControlOutput
{
  std::optional<Motion> motion;
  std::optional<ArmState> state;
};

// Decodes the operator's control messages and runs them through the guard.
class ControlLogic
{
public:
  ControlLogic(std::string robot_id, Nanos watchdog, Nanos future_skew);

  ControlOutput on_arm(const std::vector<std::uint8_t> & message, SteadyNs now);
  ControlOutput on_motion(const std::vector<std::uint8_t> & message, UnixNs now, SteadyNs steady);
  ControlOutput on_stop(const std::vector<std::uint8_t> & message);
  ControlOutput on_local_stop();
  ControlOutput on_tick(SteadyNs now);

private:
  ControlOutput stopped(const std::string & reason);
  ArmState state(bool armed, const std::string & reason) const;

  std::string robot_id_;
  Guard guard_;
  std::string session_id_;
};

}  // namespace teleop_epoch

#endif  // TELEOP_EPOCH__CONTROL_LOGIC_HPP_
