#ifndef CONTROL_LOGIC_HPP_
#define CONTROL_LOGIC_HPP_

#include "guard.hpp"
#include "messages.hpp"

#include <cstdint>
#include <optional>
#include <string>
#include <vector>

namespace teleop_epoch
{

// What a control event asks the node to do: drive (a zero motion halts at once instead of waiting
// for the base's own timeout), tell the operator the arm state, latch or reset the vehicle's
// e-stop, and record an event.
struct ControlOutput
{
  std::optional<Motion> motion;
  std::optional<ArmState> state;
  bool estop = false;
  bool estop_reset = false;
  std::optional<std::string> event;
};

// What the vehicle can do. min_turn_radius_m > 0 is a car-like (Ackermann) vehicle: it cannot turn
// on the spot, so the yaw rate is capped at |linear| / radius. Zero is a vehicle that can.
struct Limits
{
  double max_linear_mps;
  double max_angular_rps;
  double min_turn_radius_m;
};

// Decodes the operator's control messages and runs them through the guard.
class ControlLogic
{
public:
  ControlLogic(std::string robot_id, Nanos watchdog, Nanos future_skew, Limits limits);

  ControlOutput on_arm(const std::vector<std::uint8_t> & message, SteadyNs now);
  ControlOutput on_motion(const std::vector<std::uint8_t> & message, UnixNs now, SteadyNs steady);
  ControlOutput on_stop(const std::vector<std::uint8_t> & message);
  ControlOutput on_estop(const std::vector<std::uint8_t> & message);
  ControlOutput on_estop_reset(const std::vector<std::uint8_t> & message);
  ControlOutput on_local_stop();
  ControlOutput on_tick(SteadyNs now);

private:
  ControlOutput stopped(const std::string & reason);
  ArmState state(bool armed, const std::string & reason) const;

  std::string robot_id_;
  Guard guard_;
  Limits limits_;
  std::string session_id_;
  // A rejected command is recorded once per reason, not at the operator's command rate.
  std::optional<Reject> last_reject_;
};

}  // namespace teleop_epoch

#endif  // CONTROL_LOGIC_HPP_
